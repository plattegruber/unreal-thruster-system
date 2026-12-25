#include "JetselectFlightComputerComponent.h"

#include "Chaos/ChaosMarshallingManager.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SkeletalMeshComponent.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Net/UnrealNetwork.h"
#include "PBDRigidsSolver.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

#include "JetselectSimCallback.h"
#include "JetselectThrusterComponent.h"

using namespace jetselect_unreal;

namespace
{
	constexpr double RadiansPerDegree = jetselect::pi / 180.0;
	constexpr double SecondsBetweenSearches = 0.5;

	/** A component that physics does not move, and what has been seen of its motion. */
	struct FSampler
	{
		TWeakObjectPtr<const USceneComponent> Component;
		/** What it is fixed to, however far up, and so moves as one piece with. */
		TWeakObjectPtr<const USceneComponent> Carrier;
		/** Where each component from there down to it sits on its parent, itself first. */
		TArray<FTransform> Seats;
		MotionTrack Track;
	};

	/**
	 * A port on a turning station flies in a circle, which its own place and speed do not tell. The
	 * station's do. But if something in between moves, such as a turning ring, go up no further
	 * than that, and do not come back when it rests.
	 */
	const USceneComponent* FindCarrier(const USceneComponent& Component, FSampler& Sampler)
	{
		const bool bNew = Sampler.Component != &Component || !Sampler.Carrier.IsValid();
		TArray<FTransform> Seats;
		const USceneComponent* Each = &Component;
		while (const USceneComponent* Parent = Each->GetAttachParent())
		{
			const FTransform Seat = Each->GetRelativeTransform();
			const int32 Link = Seats.Num();
			const bool bFixed = bNew || (Link < Sampler.Seats.Num() && Seat.Equals(Sampler.Seats[Link], 0.0));
			// A socket may sit on a bone, which moves without a trace here.
			if (!bFixed || !Each->GetAttachSocketName().IsNone() || Each->IsUsingAbsoluteLocation() || Each->IsUsingAbsoluteRotation())
			{
				break;
			}
			Seats.Add(Seat);
			Each = Parent;
		}
		Sampler.Seats = MoveTemp(Seats);
		return Each;
	}

	struct FSlot
	{
		TWeakObjectPtr<UJetselectThrusterComponent> Thruster;
		bool bOnShip = false;
		/** From the component's frame to the body's, at rest. */
		jetselect::Quat Rotation;
	};

	// The engine renamed or added these at various times, so look for them instead of trusting a
	// version number.
	template <class T>
	Chaos::FSingleParticlePhysicsProxy* GetProxy(const T& Body)
	{
		if constexpr (requires { Body.GetPhysicsActor(); })
		{
			return Body.GetPhysicsActor();
		}
		else
		{
			return Body.ActorHandle;
		}
	}
	template <class T>
	void EnableGyroscopicTorque(T& Body)
	{
		if constexpr (requires { Body.SetGyroscopicTorqueEnabled(true); })
		{
			Body.SetGyroscopicTorqueEnabled(true);
		}
	}
	template <class T>
	bool LacksGyroscopicTorque(const T& Body)
	{
		if constexpr (requires { Body.bGyroscopicTorqueEnabled; })
		{
			return !Body.bGyroscopicTorqueEnabled;
		}
		else
		{
			return true;
		}
	}
	template <class T>
	void DisableInertiaConditioning(T& Body)
	{
		if constexpr (requires { Body.SetInertiaConditioningEnabled(false); })
		{
			Body.SetInertiaConditioningEnabled(false);
		}
	}

	/** Simulation time at the start of this frame's physics. */
	template <class T>
	double FrameStartTime(T& Solver)
	{
		if constexpr (requires { Solver.GetMarshallingManager().GetExternalTime_External() + Solver.GetAccumulatedTime(); })
		{
			return Solver.GetMarshallingManager().GetExternalTime_External() + Solver.GetAccumulatedTime();
		}
		else
		{
			return Solver.GetPhysicsResultsTime_External() + (Solver.IsUsingFixedDt() ? Solver.GetAsyncDeltaTime() : 0.0);
		}
	}

	bool IsMoving(const FBodyInstance* Body)
	{
		return Body && Body->IsInstanceSimulatingPhysics() && GetProxy(*Body) != nullptr;
	}

	FBodyInstance* GetMovingBody(const UPrimitiveComponent& Component, FName SocketOrBone)
	{
		FBodyInstance* Body = nullptr;
		const USkeletalMeshComponent* Mesh = Cast<USkeletalMeshComponent>(&Component);
		if (Mesh && !SocketOrBone.IsNone())
		{
			const FName Bone = Mesh->GetSocketBoneName(SocketOrBone);
			Body = Component.GetBodyInstance(Bone.IsNone() ? SocketOrBone : Bone);
		}
		if (Body == nullptr)
		{
			Body = Component.GetBodyInstance();
		}
		return IsMoving(Body) ? Body : nullptr;
	}

	/** The simulating body that a component is fixed to, or null. */
	FBodyInstance* FindBodyOf(const USceneComponent* Component)
	{
		FName Socket = NAME_None;
		for (const USceneComponent* Each = Component; Each; Each = Each->GetAttachParent())
		{
			if (const UPrimitiveComponent* Primitive = Cast<UPrimitiveComponent>(Each))
			{
				if (FBodyInstance* Body = GetMovingBody(*Primitive, Socket))
				{
					return Body;
				}
			}
			Socket = Each->GetAttachSocketName();
		}
		return nullptr;
	}

	/** The first component of an actor that simulates, or null. */
	UPrimitiveComponent* FindSimulatingPart(const AActor& Actor)
	{
		TInlineComponentArray<UPrimitiveComponent*> Primitives(&Actor);
		for (UPrimitiveComponent* Primitive : Primitives)
		{
			if (GetMovingBody(*Primitive, NAME_None))
			{
				return Primitive;
			}
		}
		return nullptr;
	}

	/**
	 * What to follow of a station or another ship: its root, or if that is a plain scene component,
	 * the first one that simulates. A mesh that game code moves is the station itself, whatever lies
	 * about loose on it.
	 */
	USceneComponent* FindMainPart(const AActor* Actor)
	{
		USceneComponent* Root = Actor ? Actor->GetRootComponent() : nullptr;
		if (Actor == nullptr || Cast<UPrimitiveComponent>(Root) || FindBodyOf(Root))
		{
			return Root;
		}
		USceneComponent* Part = FindSimulatingPart(*Actor);
		return Part ? Part : Root;
	}

	bool IsPartOf(const USceneComponent* Component, const void* Proxy)
	{
		const FBodyInstance* Body = FindBodyOf(Component);
		return Body && GetProxy(*Body) == Proxy;
	}

	/**
	 * Where the body was when the components on it were last moved. The engine leaves them behind
	 * until the body has turned by about 0.01 degrees, so measuring one of them against the body
	 * itself would make it drift and jump, by a metre at 5 km.
	 */
	FTransform GetBodyTransform(const FBodyInstance& Body)
	{
		const UPrimitiveComponent* Owner = Body.OwnerComponent.Get();
		return Owner && Body.InstanceBodyIndex == INDEX_NONE ? Owner->GetComponentTransform() : Body.GetUnrealWorldTransform();
	}

	/** Position in metres and rotation, as seen from a body. Ignores scale. */
	void ToLocal(const FTransform& BodyTransform, const FTransform& World, jetselect::Vec3& OutPoint, jetselect::Quat& OutRotation)
	{
		const FQuat Rotation = BodyTransform.GetRotation();
		OutPoint = metres(Rotation.UnrotateVector(World.GetLocation() - BodyTransform.GetLocation()));
		OutRotation = unit(jetselect::conjugate(rotation(Rotation)) * rotation(World.GetRotation()));
	}

	double OrInfinite(double Limit)
	{
		return Limit > 0 ? Limit : jetselect::infinity;
	}

	jetselect::Thruster MakeThruster(const UJetselectThrusterComponent& Component, jetselect::Vec3 Position, const jetselect::Quat& Rotation)
	{
		using namespace jetselect;
		Thruster Result;
		Result.position = Position;
		Result.direction = normalized(rotate(Rotation, Vec3{Component.bForwardIsExhaust ? -1.0 : 1.0, 0, 0}));
		Result.max_thrust = Component.MaxThrust;
		Result.min_thrust = Component.MinThrust;
		Result.throttling = Component.bOnOff ? Throttling::OnOff : Throttling::Continuous;
		Result.max_throttle_rate = OrInfinite(Component.ThrottleRate);
		Result.exhaust_velocity = Component.ExhaustVelocity;
		Result.availability = Component.bStuckOn ? Availability::StuckOn : Availability::Nominal;
		if (!Component.bThrusterEnabled)
		{
			Result.availability = Availability::Disabled;
		}

		const double Rate = OrInfinite(Component.GimbalRate * RadiansPerDegree);
		if (Component.Gimbal == EJetselectGimbal::Hinge && Component.HingeMin < Component.HingeMax)
		{
			Result.gimbal = Gimbal::hinge(normalized(rotate(Rotation, plain(Component.HingeAxis))),
				Component.HingeMin * RadiansPerDegree, Component.HingeMax * RadiansPerDegree, Rate);
		}
		else if (Component.Gimbal == EJetselectGimbal::Cone && Component.ConeAngle > 0)
		{
			Result.gimbal = Gimbal::cone(Component.ConeAngle * RadiansPerDegree, Rate);
		}
		return Result;
	}

	jetselect::Settings MakeSettings(const UJetselectFlightComputerComponent& Computer)
	{
		jetselect::Settings Settings;
		switch (Computer.Priority)
		{
		case EJetselectPriority::TorqueFirst: Settings.priority = jetselect::Priority::TorqueFirst; break;
		case EJetselectPriority::ForceFirst: Settings.priority = jetselect::Priority::ForceFirst; break;
		case EJetselectPriority::Balanced: Settings.priority = jetselect::Priority::Balanced; break;
		}
		Settings.objective = Computer.Objective == EJetselectObjective::MinimumFuel ? jetselect::Objective::MinimumFuel : jetselect::Objective::Smooth;
		Settings.authority_margin = Computer.AuthorityMargin;
		return Settings;
	}

	jetselect::MassProperties ReadMass(const FBodyInstance& Body)
	{
		jetselect::MassProperties Mass;
		const FTransform MassSpace = Body.GetMassSpaceLocal();
		Mass.mass = Body.GetBodyMass();
		Mass.center_of_mass = metres(MassSpace.GetLocation());
		Mass.inertia = inertia(Body.GetBodyInertiaTensor(), MassSpace.GetRotation());
		return Mass;
	}

	/** As the game thread sees it, which is as it was after the last physics step. */
	BodyReading ReadBody(const FBodyInstance& Body)
	{
		BodyReading Reading;
		Reading.mass = ReadMass(Body);
		const FTransform World = Body.GetUnrealWorldTransform();
		const jetselect::Quat Orientation = rotation(World.GetRotation());
		Reading.state = jetselect::BodyState::from_center_of_mass(
			metres(World.GetLocation()) + rotate(Orientation, Reading.mass.center_of_mass), metres(Body.GetUnrealWorldVelocity()),
			Orientation, plain(Body.GetUnrealWorldAngularVelocityInRadians()), Reading.mass);
		return Reading;
	}

	AttitudeOrder Convert(EJetselectAttitudeMode Mode)
	{
		switch (Mode)
		{
		case EJetselectAttitudeMode::Free: return AttitudeOrder::Free;
		case EJetselectAttitudeMode::Hold: return AttitudeOrder::Hold;
		case EJetselectAttitudeMode::PointAlong: return AttitudeOrder::PointAlong;
		case EJetselectAttitudeMode::PointAtPlace: return AttitudeOrder::PointAtPlace;
		case EJetselectAttitudeMode::PointAtTarget: return AttitudeOrder::PointAtTarget;
		case EJetselectAttitudeMode::Orientation: return AttitudeOrder::Orientation;
		case EJetselectAttitudeMode::MatchTarget: return AttitudeOrder::MatchTarget;
		case EJetselectAttitudeMode::BodyRate: return AttitudeOrder::BodyRate;
		case EJetselectAttitudeMode::BodyTorque: return AttitudeOrder::BodyTorque;
		}
		return AttitudeOrder::Free;
	}

	TranslationOrder Convert(EJetselectTranslationMode Mode)
	{
		switch (Mode)
		{
		case EJetselectTranslationMode::Free: return TranslationOrder::Free;
		case EJetselectTranslationMode::Velocity: return TranslationOrder::Velocity;
		case EJetselectTranslationMode::MatchTarget: return TranslationOrder::MatchTarget;
		case EJetselectTranslationMode::GoToPlace: return TranslationOrder::GoToPlace;
		case EJetselectTranslationMode::GoToTarget: return TranslationOrder::GoToTarget;
		case EJetselectTranslationMode::BodyVelocity: return TranslationOrder::BodyVelocity;
		case EJetselectTranslationMode::BodyForce: return TranslationOrder::BodyForce;
		}
		return TranslationOrder::Free;
	}

	EJetselectStatus Convert(jetselect::Status Status)
	{
		switch (Status)
		{
		case jetselect::Status::Ok: return EJetselectStatus::Ok;
		case jetselect::Status::Saturated: return EJetselectStatus::Saturated;
		case jetselect::Status::Underactuated: return EJetselectStatus::Underactuated;
		case jetselect::Status::IterationLimit: return EJetselectStatus::IterationLimit;
		case jetselect::Status::InvalidInput: return EJetselectStatus::InvalidInput;
		}
		return EJetselectStatus::InvalidInput;
	}

	double SecondsOrNever(double Seconds)
	{
		return jetselect::is_finite(Seconds) ? Seconds : -1;
	}

	FJetselectReport MakeReport(const jetselect::Report& In)
	{
		FJetselectReport Out;
		Out.Status = Convert(In.status);
		Out.RequestedForce = plain<FVector>(In.requested.force);
		Out.AchievedForce = plain<FVector>(In.achieved.force);
		Out.RequestedTorque = plain<FVector>(In.requested.torque);
		Out.AchievedTorque = plain<FVector>(In.achieved.torque);
		Out.ForceFraction = In.force_fraction;
		Out.TorqueFraction = In.torque_fraction;
		Out.AngleError = In.attitude.error / RadiansPerDegree;
		Out.TurnRateError = In.attitude.rate_error / RadiansPerDegree;
		Out.Distance = centimetres(In.translation.error);
		Out.SpeedError = centimetres(In.translation.rate_error);
		Out.TimeToTurn = SecondsOrNever(In.attitude.time_to_go);
		Out.TimeToArrive = SecondsOrNever(In.translation.time_to_go);
		Out.bAttitudeReached = In.attitude.arrived;
		Out.bTranslationReached = In.translation.arrived;
		Out.PropellantFlow = In.propellant_flow;
		Out.SolverIterations = In.solver_iterations;
		return Out;
	}

	/** After a new order, what the physics thread last said about arriving was about the old one. */
	void ForgetProgress(FJetselectReport& Report)
	{
		Report.bAttitudeReached = false;
		Report.bTranslationReached = false;
		Report.TimeToTurn = -1;
		Report.TimeToArrive = -1;
	}

	/** Raw pushes and an idle order never arrive anywhere. */
	bool HasArrived(const FJetselectCommand& Command, const jetselect::Report& Report)
	{
		const bool bTurn = Command.Attitude != EJetselectAttitudeMode::Free && Command.Attitude != EJetselectAttitudeMode::BodyTorque;
		const bool bTravel = Command.Translation != EJetselectTranslationMode::Free && Command.Translation != EJetselectTranslationMode::BodyForce;
		return (bTurn || bTravel) && (!bTurn || Report.attitude.arrived) && (!bTravel || Report.translation.arrived);
	}
}

struct FJetselectFlight
{
	FJetselectSimCallback* Callback = nullptr;
	FDelegateHandle PreTickHandle;

	// Thrusters keep their place in the list. One that leaves is switched off instead of removed,
	// so that the solver's memory of the others stays meaningful.
	TArray<FSlot> Slots;
	jetselect::Ship Ship;
	const void* BodyProxy = nullptr;
	uint32 RegistryVersion = 0;
	double NextSearch = 0;

	uint32 LayoutSerial = 1;
	uint32 CommandSerial = 1;
	FSampler AttitudeSampler;
	FSampler TranslationSampler;
	FSampler FrameSampler;

	jetselect::StepResult Result;
	bool bActive = false;
	bool bShowingOutputs = false;
	bool bArrivalReported = false;
	bool bSaturated = false;
	bool bConfigurePending = false;
	bool bSetupLogged = false;
	double LogSetupAt = 0;
	bool bLayoutChanged = true;

	bool bHasLayoutReport = false;
	jetselect::Ship AnalyzedShip;
	FJetselectLayoutReport LayoutReport;

	FJetselectTracked Track(const USceneComponent* Component, FSampler& Sampler, double FrameEnd, double DeltaTime) const;
	std::optional<Target> Look(const USceneComponent* Component, const FSampler& Sampler, double DeltaTime) const;
};

FJetselectTracked FJetselectFlight::Track(const USceneComponent* Component, FSampler& Sampler, double FrameEnd, double DeltaTime) const
{
	FJetselectTracked Out;
	if (!IsValid(Component))
	{
		Sampler = FSampler();
		return Out;
	}

	const FTransform World = Component->GetComponentTransform();
	if (const FBodyInstance* Other = FindBodyOf(Component))
	{
		Sampler = FSampler();
		if (GetProxy(*Other) == BodyProxy)
		{
			return Out; // part of this very ship
		}
		Out.bValid = true;
		Out.Proxy = GetProxy(*Other);
		ToLocal(GetBodyTransform(*Other), World, Out.Point, Out.Rotation);
		return Out;
	}

	// Whatever moves it has already done so for this frame, so this is where it will be at the end
	// of the frame.
	Out.bValid = true;
	Out.SampleTime = FrameEnd;
	const USceneComponent* Carrier = FindCarrier(*Component, Sampler);
	const FTransform CarrierWorld = Carrier->GetComponentTransform();
	ToLocal(CarrierWorld, World, Out.Point, Out.Rotation);
	const jetselect::Vec3 Position = metres(CarrierWorld.GetLocation());
	const jetselect::Quat Orientation = rotation(CarrierWorld.GetRotation());
	if (Sampler.Component == Component && Sampler.Carrier == Carrier)
	{
		Out.Sampled = Sampler.Track.see(Position, Orientation, DeltaTime);
	}
	else
	{
		Out.Sampled.position = Position;
		Out.Sampled.orientation = Orientation;
		Out.Sampled.velocity = metres(Carrier->GetComponentVelocity());
		Sampler.Component = Component;
		Sampler.Carrier = Carrier;
		Sampler.Track = MotionTrack(Out.Sampled);
	}
	return Out;
}

/** How something moves right now, for questions between physics steps. Leaves the sampler as it is. */
std::optional<Target> FJetselectFlight::Look(const USceneComponent* Component, const FSampler& Sampler, double DeltaTime) const
{
	FSampler Copy = Sampler;
	const FJetselectTracked Tracked = Track(Component, Copy, 0, DeltaTime);
	if (!Tracked.bValid)
	{
		return std::nullopt;
	}
	Target Seen;
	Seen.point = Tracked.Point;
	Seen.rotation = Tracked.Rotation;
	Seen.body = Tracked.Sampled;
	Seen.simulated = Tracked.Proxy != nullptr;
	if (const FBodyInstance* Body = Tracked.Proxy ? FindBodyOf(Component) : nullptr)
	{
		const BodyReading Reading = ReadBody(*Body);
		Seen.body = Reading.state;
		Seen.center_of_mass = Reading.mass.center_of_mass;
	}
	return Seen;
}

UJetselectFlightComputerComponent::UJetselectFlightComputerComponent()
	: Flight(MakePimpl<FJetselectFlight>())
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PostPhysics; // read results in the frame that made them
	SetIsReplicatedByDefault(true);
}

UJetselectFlightComputerComponent::~UJetselectFlightComputerComponent() = default;

void UJetselectFlightComputerComponent::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
	Super::GetLifetimeReplicatedProps(OutLifetimeProps);
	DOREPLIFETIME(UJetselectFlightComputerComponent, Command);
}

void UJetselectFlightComputerComponent::OnRep_Command()
{
	++Flight->CommandSerial;
	Flight->bArrivalReported = false;
	ForgetProgress(Report);
}

void UJetselectFlightComputerComponent::BeginPlay()
{
	Super::BeginPlay();

	// Try again later if there is no body yet, for example because physics is switched on in play.
	Flight->bConfigurePending = bConfigureBodyForSpace && !ConfigureBodyForSpace();
	Flight->LogSetupAt = GetWorld()->GetTimeSeconds() + 1;

	FPhysScene* Scene = GetWorld() ? GetWorld()->GetPhysicsScene() : nullptr;
	if (Scene && Scene->GetSolver())
	{
		Flight->Callback = Scene->GetSolver()->CreateAndRegisterSimCallbackObject_External<FJetselectSimCallback>();
		Flight->PreTickHandle = Scene->OnPhysScenePreTick.AddUObject(this, &UJetselectFlightComputerComponent::BeforePhysics);
	}
	else
	{
		UE_LOG(LogJetselect, Error, TEXT("%s: this world has no physics scene, so the flight computer cannot run."), *GetPathName());
	}
}

void UJetselectFlightComputerComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	FPhysScene* Scene = GetWorld() ? GetWorld()->GetPhysicsScene() : nullptr;
	if (Scene)
	{
		Scene->OnPhysScenePreTick.Remove(Flight->PreTickHandle);
		if (Flight->Callback && Scene->GetSolver())
		{
			Scene->GetSolver()->UnregisterAndFreeSimCallbackObject_External(Flight->Callback);
		}
	}
	Flight->Callback = nullptr;
	ClearOutputs();
	Super::EndPlay(EndPlayReason);
}

// ---- Setup ----

FBodyInstance* UJetselectFlightComputerComponent::FindBody() const
{
	if (ChosenBody)
	{
		return GetMovingBody(*ChosenBody, ChosenBone);
	}
	const AActor* Owner = GetOwner();
	if (Owner == nullptr)
	{
		return nullptr;
	}
	if (FBodyInstance* Body = FindBodyOf(Owner->GetRootComponent()))
	{
		return Body;
	}
	const UPrimitiveComponent* Part = FindSimulatingPart(*Owner);
	return Part ? GetMovingBody(*Part, NAME_None) : nullptr;
}

void UJetselectFlightComputerComponent::SetPhysicsBody(UPrimitiveComponent* Component, FName Bone)
{
	ChosenBody = Component;
	ChosenBone = Bone;
	if (HasBegunPlay())
	{
		Flight->bConfigurePending = bConfigureBodyForSpace && !ConfigureBodyForSpace();
	}
}

bool UJetselectFlightComputerComponent::ConfigureBodyForSpace()
{
	FBodyInstance* Body = FindBody();
	if (Body == nullptr)
	{
		return false;
	}
	Body->LinearDamping = 0;
	Body->AngularDamping = 0;
	Body->UpdateDampingProperties();
	Body->SetEnableGravity(false);
	EnableGyroscopicTorque(*Body);
	DisableInertiaConditioning(*Body);

	constexpr float SpinLimit = UE_TWO_PI * 10;
	if (Body->GetMaxAngularVelocityInRadians() < SpinLimit)
	{
		Body->SetMaxAngularVelocityInRadians(SpinLimit, false);
	}

	// Chaos puts slow bodies to sleep, which would stop a gentle drift dead.
	Body->SleepFamily = ESleepFamily::Custom;
	Body->CustomSleepThresholdMultiplier = 0;
	FPhysicsCommand::ExecuteWrite(GetProxy(*Body), [](const FPhysicsActorHandle& Actor)
	{
		if (FPhysicsInterface::IsRigidBody(Actor))
		{
			FPhysicsInterface::SetSleepThresholdMultiplier_AssumesLocked(Actor, 0);
		}
	});
	Body->WakeInstance();
	return true;
}

void UJetselectFlightComputerComponent::RefreshThrusters()
{
	for (const FSlot& Slot : Flight->Slots)
	{
		if (UJetselectThrusterComponent* Thruster = Slot.Thruster.Get())
		{
			Thruster->ForgetRestTransform();
			Thruster->ClearOutputs();
		}
	}
	Flight->Slots.Reset();
	Flight->Ship.thrusters.clear();
	Flight->RegistryVersion = 0;
	Flight->bLayoutChanged = true;
	++Flight->LayoutSerial;
}

void UJetselectFlightComputerComponent::FindThrusters(TArray<UJetselectThrusterComponent*>& OutThrusters) const
{
	OutThrusters.Reset();
	const AActor* Owner = GetOwner();
	if (Owner == nullptr)
	{
		return;
	}
	Owner->GetComponents(OutThrusters);

	// Parts that are actors of their own, unless they fly themselves.
	TArray<AActor*> Open;
	Owner->GetAttachedActors(Open);
	while (!Open.IsEmpty())
	{
		const AActor* Part = Open.Pop();
		if (Part == nullptr || Part->FindComponentByClass<UJetselectFlightComputerComponent>())
		{
			continue;
		}
		TArray<UJetselectThrusterComponent*> Found;
		Part->GetComponents(Found);
		OutThrusters.Append(Found);
		Part->GetAttachedActors(Open, false);
	}
}

void UJetselectFlightComputerComponent::UpdateThrusters(FBodyInstance* Body)
{
	FJetselectFlight& F = *Flight;
	const bool bNewBody = F.BodyProxy != GetProxy(*Body);
	F.BodyProxy = GetProxy(*Body);

	const uint32 Version = UJetselectThrusterComponent::GetRegistryVersion();
	const double Now = GetWorld()->GetTimeSeconds();
	if (F.RegistryVersion != Version || Now >= F.NextSearch)
	{
		F.RegistryVersion = Version;
		F.NextSearch = Now + SecondsBetweenSearches;

		TArray<UJetselectThrusterComponent*> Found;
		FindThrusters(Found);
		Found.RemoveAll([&F](const UJetselectThrusterComponent* Each)
		{
			return !IsPartOf(Each, F.BodyProxy) || F.Slots.ContainsByPredicate([Each](const FSlot& Slot) { return Slot.Thruster == Each; });
		});
		const auto HasLeft = [](const FSlot& Slot) { return !Slot.bOnShip; };
		if (F.Slots.Num() + Found.Num() > static_cast<int32>(jetselect::max_thrusters) && F.Slots.ContainsByPredicate(HasLeft))
		{
			// Make room by dropping the ones that have left. The rest get new numbers, which costs
			// the solver its memory, so not unless there is room to be made.
			F.Slots.RemoveAll(HasLeft);
			for (FSlot& Slot : F.Slots)
			{
				Slot.bOnShip = false; // measure it again
			}
			F.Ship.thrusters.clear();
			++F.LayoutSerial;
		}
		// Any beyond the limit are ignored until one of these leaves.
		for (UJetselectThrusterComponent* Each : Found)
		{
			if (F.Slots.Num() < static_cast<int32>(jetselect::max_thrusters))
			{
				F.Slots.AddDefaulted_GetRef().Thruster = Each;
			}
		}
	}

	const std::size_t OldCount = F.Ship.thrusters.size();
	F.Ship.thrusters.resize(static_cast<std::size_t>(F.Slots.Num()));
	F.bLayoutChanged |= bNewBody || OldCount != F.Ship.thrusters.size();

	const FTransform BodyTransform = GetBodyTransform(*Body);
	for (int32 Index = 0; Index < F.Slots.Num(); ++Index)
	{
		FSlot& Slot = F.Slots[Index];
		jetselect::Thruster& Entry = F.Ship.thrusters[static_cast<std::size_t>(Index)];
		UJetselectThrusterComponent* Thruster = Slot.Thruster.Get();
		if (Thruster == nullptr || !Thruster->IsRegistered() || !IsPartOf(Thruster, F.BodyProxy))
		{
			F.bLayoutChanged |= Slot.bOnShip;
			Slot.bOnShip = false;
			Entry.availability = jetselect::Availability::Disabled;
			if (!jetselect::is_finite(Entry.max_thrust))
			{
				// Never was on the ship, so there is nothing sensible in here yet.
				Entry.direction = {1, 0, 0};
				Entry.max_thrust = 0;
			}
			if (Thruster)
			{
				Thruster->ClearOutputs();
			}
			continue;
		}

		jetselect::Vec3 Position = Entry.position;
		const bool bMeasure = bNewBody || !Slot.bOnShip || Thruster->bFollowMotion;
		if (bMeasure)
		{
			ToLocal(BodyTransform, Thruster->GetRestTransform(), Position, Slot.Rotation);
		}
		jetselect::Thruster Fresh = MakeThruster(*Thruster, Position, Slot.Rotation);

		// An engine arm in motion is not worth a new layout report every frame.
		jetselect::Thruster Old = Entry;
		if (Thruster->bFollowMotion)
		{
			Old.position = Fresh.position;
			Old.direction = Fresh.direction;
			Old.gimbal.axis = Fresh.gimbal.axis;
		}
		F.bLayoutChanged |= !Slot.bOnShip || !(Old == Fresh);
		Slot.bOnShip = true;
		Entry = Fresh;
	}
}

FBodyInstance* UJetselectFlightComputerComponent::DescribeShip(jetselect::Ship& OutShip, TArray<UJetselectThrusterComponent*>& OutThrusters) const
{
	OutShip = jetselect::Ship();
	OutShip.settings = MakeSettings(*this);
	OutThrusters.Reset();

	FBodyInstance* Body = FindBody();
	FTransform BodyTransform = GetOwner() ? GetOwner()->GetActorTransform() : FTransform::Identity;
	if (Body)
	{
		BodyTransform = GetBodyTransform(*Body);
		OutShip.body = ReadMass(*Body);
	}
	const auto Add = [&](UJetselectThrusterComponent* Thruster, jetselect::Vec3 Position, const jetselect::Quat& Rotation)
	{
		OutThrusters.Add(Thruster);
		OutShip.thrusters.push_back(MakeThruster(*Thruster, Position, Rotation));
	};

	// In flight, the thrusters in use, as they were measured then. Measuring again would give
	// slightly different numbers each time the ship has moved.
	const FJetselectFlight& F = *Flight;
	if (Body && GetProxy(*Body) == F.BodyProxy)
	{
		const std::size_t Count = FMath::Min(static_cast<std::size_t>(F.Slots.Num()), F.Ship.thrusters.size());
		for (std::size_t Index = 0; Index < Count; ++Index)
		{
			const FSlot& Slot = F.Slots[static_cast<int32>(Index)];
			UJetselectThrusterComponent* Thruster = Slot.Thruster.Get();
			if (Slot.bOnShip && Thruster && IsPartOf(Thruster, F.BodyProxy))
			{
				Add(Thruster, F.Ship.thrusters[Index].position, Slot.Rotation);
			}
		}
	}

	TArray<UJetselectThrusterComponent*> Found;
	FindThrusters(Found);
	for (UJetselectThrusterComponent* Thruster : Found)
	{
		const bool bFits = OutThrusters.Num() < static_cast<int32>(jetselect::max_thrusters);
		if (bFits && !OutThrusters.Contains(Thruster) && (Body == nullptr || IsPartOf(Thruster, GetProxy(*Body))))
		{
			jetselect::Vec3 Position;
			jetselect::Quat Rotation;
			ToLocal(BodyTransform, Thruster->GetRestTransform(), Position, Rotation);
			Add(Thruster, Position, Rotation);
		}
	}
	return Body;
}

TArray<FString> UJetselectFlightComputerComponent::CheckSetup()
{
	TArray<FString> Problems;
	jetselect::Ship Ship;
	TArray<UJetselectThrusterComponent*> Thrusters;
	const FBodyInstance* Body = DescribeShip(Ship, Thrusters);

	if (Body == nullptr)
	{
		Problems.Add(TEXT("No body of this actor simulates physics. Turn on Simulate Physics on its root mesh and give it collision, or call SetPhysicsBody."));
	}
	else
	{
		if (Body->LinearDamping != 0 || Body->AngularDamping != 0)
		{
			Problems.Add(TEXT("The body has damping, which acts like air. Call ConfigureBodyForSpace."));
		}
		if (Body->bEnableGravity && ExternalAcceleration.IsZero())
		{
			Problems.Add(TEXT("The body has gravity on, which the flight computer does not know about. Call ConfigureBodyForSpace, or set ExternalAcceleration to match."));
		}
		if (LacksGyroscopicTorque(*Body))
		{
			Problems.Add(TEXT("Gyroscopic torque is off, so spinning ships will not tumble as real ones do. Call ConfigureBodyForSpace."));
		}
		if (Body->GetSleepThresholdMultiplier() > 0)
		{
			Problems.Add(TEXT("The body can fall asleep, which stops slow drifting. Call ConfigureBodyForSpace."));
		}
	}

	// Chaos moves things by one substep per async step, and by no more than this.
	const UPhysicsSettings& Physics = *UPhysicsSettings::Get();
	const float LongestStep = Physics.bSubstepping ? Physics.MaxSubstepDeltaTime : Physics.MaxPhysicsDeltaTime;
	if (Physics.bTickPhysicsAsync && LongestStep > 0 && Physics.AsyncFixedTimeStepSize > LongestStep)
	{
		Problems.Add(TEXT("Async physics steps are longer than Unreal moves things in one of them, so ships will fly too slowly. Turn off Substepping, and keep Async Fixed Time Step Size within Max Physics Delta Time."));
	}

	TArray<UJetselectThrusterComponent*> Found;
	FindThrusters(Found);
	if (Found.IsEmpty())
	{
		Problems.Add(TEXT("There are no Jetselect Thrusters on this actor or on actors attached to it."));
	}
	int32 Attached = 0;
	for (const UJetselectThrusterComponent* Thruster : Found)
	{
		if (Thruster->MaxThrust <= 0)
		{
			Problems.Add(FString::Printf(TEXT("%s has no Max Thrust, so it does nothing."), *Thruster->GetName()));
		}
		if (Body == nullptr || IsPartOf(Thruster, GetProxy(*Body)))
		{
			++Attached;
		}
		else
		{
			Problems.Add(FString::Printf(TEXT("%s is not attached to the ship's body, so it does nothing."), *Thruster->GetName()));
		}
	}
	if (Attached > Thrusters.Num())
	{
		Problems.Add(FString::Printf(TEXT("There are %d thrusters, and only %d are used. To use more, run package_unreal.py with --max-thrusters."),
			Attached, Thrusters.Num()));
	}

	if (Body)
	{
		const jetselect::Validation Validation = jetselect::validate(Ship);
		for (const jetselect::ProblemReport& Each : Validation.problems)
		{
			const FString Text = UTF8_TO_TCHAR(jetselect::describe(Each.problem));
			const bool bNamed = Each.thruster < static_cast<std::size_t>(Thrusters.Num());
			Problems.Add(bNamed ? FString::Printf(TEXT("%s: %s"), *Thrusters[static_cast<int32>(Each.thruster)]->GetName(), *Text) : Text);
		}
		CheckOrder(*Body, Problems);
	}
	return Problems;
}

void UJetselectFlightComputerComponent::CheckOrder(const FBodyInstance& Body, TArray<FString>& Problems) const
{
	const FlightOrder Order = MakeOrder(Body, IsValid(ReferenceFrame));
	Targets Seen;
	const auto Find = [&](const USceneComponent* Component, std::optional<Target>& Out, const TCHAR* What)
	{
		if (!IsValid(Component))
		{
			Problems.Add(FString::Printf(TEXT("The %s order needs a target, and it has none."), What));
			return;
		}
		if (IsPartOf(Component, GetProxy(Body)))
		{
			Problems.Add(FString::Printf(TEXT("The target of the %s order, %s, is part of the ship itself."), What, *Component->GetName()));
			return;
		}
		const FTransform World = Component->GetComponentTransform();
		Out.emplace();
		Out->body.position = metres(World.GetLocation());
		Out->body.orientation = rotation(World.GetRotation());
	};
	if (follows_target(Order.attitude))
	{
		Find(Command.AttitudeTarget, Seen.attitude, TEXT("attitude"));
	}
	if (follows_target(Order.translation))
	{
		Find(Command.TranslationTarget, Seen.translation, TEXT("translation"));
	}

	jetselect::BodyState Self;
	Self.position = metres(Body.GetUnrealWorldTransform().GetLocation());
	Self.orientation = rotation(Body.GetUnrealWorldTransform().GetRotation());
	for (const jetselect::ProblemReport& Each : jetselect::validate(make_command(Order, Self, Seen, Frame(), {})).problems)
	{
		Problems.Add(FString::Printf(TEXT("The order: %s"), UTF8_TO_TCHAR(jetselect::describe(Each.problem))));
	}
}

// ---- Orders ----

void UJetselectFlightComputerComponent::SetCommand(const FJetselectCommand& NewCommand)
{
	if (Command != NewCommand)
	{
		Command = NewCommand;
		OnRep_Command();
	}
}

void UJetselectFlightComputerComponent::FreeAttitude()
{
	FJetselectCommand New = Command;
	New.Attitude = EJetselectAttitudeMode::Free;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::HoldAttitude()
{
	FJetselectCommand New = Command;
	New.Attitude = EJetselectAttitudeMode::Hold;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::PointAxisAt(FVector BodyAxis, FVector WorldLocation)
{
	FJetselectCommand New = Command;
	New.Attitude = EJetselectAttitudeMode::PointAtPlace;
	New.BodyAxis = BodyAxis;
	New.Aim = WorldLocation;
	New.bAimMovesWithFrame = false;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::PointAxisAlong(FVector BodyAxis, FVector WorldDirection)
{
	FJetselectCommand New = Command;
	New.Attitude = EJetselectAttitudeMode::PointAlong;
	New.BodyAxis = BodyAxis;
	New.Aim = WorldDirection;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::PointAxisAtComponent(FVector BodyAxis, USceneComponent* Target)
{
	FJetselectCommand New = Command;
	New.Attitude = EJetselectAttitudeMode::PointAtTarget;
	New.BodyAxis = BodyAxis;
	New.AttitudeTarget = Target;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::SetTargetOrientation(FRotator WorldRotation)
{
	FJetselectCommand New = Command;
	New.Attitude = EJetselectAttitudeMode::Orientation;
	New.Rotation = WorldRotation.Quaternion();
	SetCommand(New);
}

void UJetselectFlightComputerComponent::MatchOrientationOf(USceneComponent* Target, FRotator RelativeRotation)
{
	FJetselectCommand New = Command;
	New.Attitude = EJetselectAttitudeMode::MatchTarget;
	New.AttitudeTarget = Target;
	New.Rotation = RelativeRotation.Quaternion();
	SetCommand(New);
}

void UJetselectFlightComputerComponent::FreeTranslation()
{
	FJetselectCommand New = Command;
	New.Translation = EJetselectTranslationMode::Free;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::SetTargetVelocity(FVector WorldVelocity)
{
	FJetselectCommand New = Command;
	New.Translation = EJetselectTranslationMode::Velocity;
	New.Velocity = WorldVelocity;
	New.ControlPoint = nullptr;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::MatchVelocityWith(USceneComponent* Target)
{
	FJetselectCommand New = Command;
	New.Translation = EJetselectTranslationMode::MatchTarget;
	New.TranslationTarget = Target;
	New.TargetOffset = FVector::ZeroVector;
	New.ControlPoint = nullptr;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::GoTo(FVector WorldLocation, double MaxSpeed)
{
	FJetselectCommand New = Command;
	New.Translation = EJetselectTranslationMode::GoToPlace;
	New.Location = WorldLocation;
	New.MaxSpeed = MaxSpeed;
	New.ControlPoint = nullptr;
	New.bLocationMovesWithFrame = false;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::GoToComponent(USceneComponent* Target, USceneComponent* MyControlPoint, double MaxSpeed, FVector Offset)
{
	FJetselectCommand New = Command;
	New.Translation = EJetselectTranslationMode::GoToTarget;
	New.TranslationTarget = Target;
	New.TargetOffset = Offset;
	New.ControlPoint = MyControlPoint;
	New.MaxSpeed = MaxSpeed;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::Coast()
{
	FJetselectCommand New = Command;
	New.Attitude = EJetselectAttitudeMode::Free;
	New.Translation = EJetselectTranslationMode::Free;
	SetCommand(New);
}

void UJetselectFlightComputerComponent::HoldStation(AActor* Target, FVector Offset, FRotator RelativeRotation, double MaxSpeed)
{
	USceneComponent* Part = FindMainPart(Target);
	MatchOrientationOf(Part, RelativeRotation);
	GoToComponent(Part, nullptr, MaxSpeed, Offset);
}

void UJetselectFlightComputerComponent::SetPilotInput(FVector Translation, FVector Rotation)
{
	const FVector One(1, 1, 1);
	const FVector Push = Translation.BoundToBox(-One, One);
	FJetselectCommand New = Command;
	New.Attitude = EJetselectAttitudeMode::BodyRate;
	New.BodyRate = Rotation.BoundToBox(-One, One) * PilotMaxTurnRate;
	New.ControlPoint = nullptr;
	if (bPilotFlightAssist)
	{
		New.Translation = EJetselectTranslationMode::BodyVelocity;
		New.Velocity = Push * PilotMaxSpeed;
	}
	else
	{
		// Full stick is as hard as the ship can push that way without turning. This is far cheaper
		// than a layout report, and so can be done every frame.
		New.Translation = EJetselectTranslationMode::BodyForce;
		New.BodyForce = FVector::ZeroVector;
		const double Most = Push.GetAbsMax();
		jetselect::Ship Ship;
		TArray<UJetselectThrusterComponent*> Thrusters;
		if (Most > 0 && DescribeShip(Ship, Thrusters))
		{
			const jetselect::Authority Limit = jetselect::authority(Ship, {plain(Push / Most), {}});
			New.BodyForce = Push * Limit.scale;
		}
	}
	SetCommand(New);
}

// ---- Every frame ----

FlightOrder UJetselectFlightComputerComponent::MakeOrder(const FBodyInstance& Body, bool bHasFrame) const
{
	FlightOrder Order;
	Order.attitude = Convert(Command.Attitude);
	Order.body_axis = plain(Command.BodyAxis);
	Order.aim = plain(Command.Aim);
	Order.aim_place = Place{metres(Command.Aim), Command.bAimMovesWithFrame && bHasFrame};
	Order.orientation = rotation(Command.Rotation);
	Order.body_rate = plain(Command.BodyRate) * RadiansPerDegree;
	Order.body_torque = plain(Command.BodyTorque);
	Order.max_turn_rate = OrInfinite(MaxTurnRate * RadiansPerDegree);
	Order.angle_tolerance = FMath::Max(AngleTolerance, 0.001) * RadiansPerDegree;
	Order.turn_to_burn = bTurnToBurn;

	Order.translation = Convert(Command.Translation);
	Order.velocity = metres(Command.Velocity);
	Order.place = Place{metres(Command.Location), Command.bLocationMovesWithFrame && bHasFrame};
	Order.offset = metres(Command.TargetOffset);
	Order.body_velocity = metres(Command.Velocity);
	Order.body_force = plain(Command.BodyForce);
	Order.max_speed = OrInfinite(metres(Command.MaxSpeed));
	Order.position_tolerance = metres(FMath::Max(PositionTolerance, 0.001));
	Order.velocity_tolerance = metres(FMath::Max(VelocityTolerance, 0.001));
	Order.external_acceleration = metres(ExternalAcceleration);
	if (IsValid(Command.ControlPoint))
	{
		jetselect::Vec3 Point;
		jetselect::Quat Unused;
		ToLocal(GetBodyTransform(Body), Command.ControlPoint->GetComponentTransform(), Point, Unused);
		Order.control_point = Point;
	}
	return Order;
}

void UJetselectFlightComputerComponent::BeforePhysics(FPhysScene_Chaos* Scene, float DeltaTime)
{
	FJetselectFlight& F = *Flight;
	if (F.Callback == nullptr)
	{
		return;
	}
	// Chaos keeps using the last input it was given, so there has to be one every frame, even if
	// all it says is "do nothing".
	FJetselectSimInput& Input = *F.Callback->GetProducerInputData_External();
	Input.Reset();
	F.bActive = false;

	FBodyInstance* Body = bThrustersEnabled && DeltaTime > 0 ? FindBody() : nullptr;
	if (Body == nullptr)
	{
		return;
	}
	if (F.bConfigurePending)
	{
		F.bConfigurePending = !ConfigureBodyForSpace();
	}
	UpdateThrusters(Body);
	F.Ship.settings = MakeSettings(*this);

	const double FrameEnd = FrameStartTime(*Scene->GetSolver()) + DeltaTime;
	const USceneComponent* FramePart = FindMainPart(ReferenceFrame);

	F.bActive = true;
	Input.bActive = true;
	Input.bApply = bApplyForces;
	Input.Proxy = GetProxy(*Body);
	Input.LayoutSerial = F.LayoutSerial;
	Input.CommandSerial = F.CommandSerial;
	Input.Ship = F.Ship;
	Input.Frame = F.Track(FramePart, F.FrameSampler, FrameEnd, DeltaTime);

	Input.Order = MakeOrder(*Body, Input.Frame.bValid);
	Input.AttitudeTarget = F.Track(follows_target(Input.Order.attitude) ? Command.AttitudeTarget.Get() : nullptr, F.AttitudeSampler, FrameEnd, DeltaTime);
	Input.TranslationTarget = F.Track(follows_target(Input.Order.translation) ? Command.TranslationTarget.Get() : nullptr, F.TranslationSampler, FrameEnd, DeltaTime);
}

void UJetselectFlightComputerComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (Flight->Callback == nullptr)
	{
		return;
	}
	ReadOutputs();
}

void UJetselectFlightComputerComponent::ReadOutputs()
{
	FJetselectFlight& F = *Flight;
	bool bNew = false;
	bool bOldOrder = false;
	bool bArrived = false;
	while (const auto Output = F.Callback->PopOutputData_External())
	{
		// Old numbering, or from before the thrusters were shut down.
		if (!Output->bRan || Output->LayoutSerial != F.LayoutSerial || !F.bActive)
		{
			continue;
		}
		F.Result = Output->Result;
		bNew = true;
		bOldOrder = Output->CommandSerial != F.CommandSerial;
		if (!bOldOrder && !F.bArrivalReported && HasArrived(Command, Output->Result.report))
		{
			F.bArrivalReported = true;
			bArrived = true;
		}
	}
	if (!F.bActive && F.bShowingOutputs)
	{
		ClearOutputs();
	}

	if (bNew)
	{
		F.bShowingOutputs = true;
		Report = MakeReport(F.Result.report);
		if (bOldOrder)
		{
			ForgetProgress(Report);
		}
		const int32 Count = FMath::Min(F.Slots.Num(), static_cast<int32>(F.Result.thrusters.size()));
		for (int32 Index = 0; Index < Count; ++Index)
		{
			UJetselectThrusterComponent* Thruster = F.Slots[Index].Thruster.Get();
			if (Thruster == nullptr || !F.Slots[Index].bOnShip)
			{
				continue;
			}
			const jetselect::ThrusterOutput& Out = F.Result.thrusters[static_cast<std::size_t>(Index)];
			const jetselect::Vec3 Swivel = rotate(jetselect::conjugate(F.Slots[Index].Rotation), Out.gimbal);
			Thruster->Throttle = Out.throttle;
			Thruster->Thrust = Out.thrust;
			Thruster->GimbalRotation = unreal_rotation<FQuat>(jetselect::Quat::from_rotation_vector(Swivel)).Rotator();
			Thruster->PropellantFlow = Out.mass_flow;
			Thruster->bAtLimit = Out.at_limit;
		}
	}

#if ENABLE_DRAW_DEBUG
	if (bDrawForces && F.bShowingOutputs)
	{
		for (const FSlot& Slot : F.Slots)
		{
			const UJetselectThrusterComponent* Thruster = Slot.Thruster.Get();
			if (Thruster && Slot.bOnShip && Thruster->Thrust > 0)
			{
				// Drawn as exhaust, so away from the push.
				const FQuat Rest = const_cast<UJetselectThrusterComponent*>(Thruster)->GetRestTransform().GetRotation();
				const FVector Push = Rest.RotateVector(Thruster->GimbalRotation.RotateVector(FVector(Thruster->bForwardIsExhaust ? -1 : 1, 0, 0)));
				const FVector Start = Thruster->GetComponentLocation();
				DrawDebugLine(GetWorld(), Start, Start - Push * Thruster->Thrust * DrawScale, FColor::Orange);
			}
		}
	}
#endif

	if (!F.bSetupLogged && GetWorld()->GetTimeSeconds() >= F.LogSetupAt)
	{
		F.bSetupLogged = true;
		for (const FString& Problem : CheckSetup())
		{
			UE_LOG(LogJetselect, Warning, TEXT("%s: %s"), *GetNameSafe(GetOwner()), *Problem);
		}
	}

	// Handlers may do anything, including destroying this ship, so they come last.
	const TWeakObjectPtr<UJetselectFlightComputerComponent> Self(this);
	const bool bSaturated = Report.Status == EJetselectStatus::Saturated;
	const bool bSaturationChanged = bSaturated != F.bSaturated;
	F.bSaturated = bSaturated;
	const bool bLayoutChanged = F.bActive && F.bLayoutChanged;
	if (bLayoutChanged)
	{
		F.bLayoutChanged = false;
	}
	if (bSaturationChanged)
	{
		OnSaturationChanged.Broadcast(bSaturated);
	}
	if (bLayoutChanged && Self.IsValid() && OnLayoutIssue.IsBound())
	{
		const FJetselectLayoutReport Layout = GetLayoutReport();
		if (!Layout.Issues.IsEmpty())
		{
			OnLayoutIssue.Broadcast(Layout);
		}
	}
	if (bArrived && Self.IsValid())
	{
		OnArrived.Broadcast();
	}
}

void UJetselectFlightComputerComponent::ClearOutputs()
{
	FJetselectFlight& F = *Flight;
	for (const FSlot& Slot : F.Slots)
	{
		if (UJetselectThrusterComponent* Thruster = Slot.Thruster.Get())
		{
			Thruster->ClearOutputs();
		}
	}
	F.Result = jetselect::StepResult();
	F.bShowingOutputs = false;
	Report = FJetselectReport();
}

// ---- Telemetry ----

const jetselect::StepResult& UJetselectFlightComputerComponent::GetLastStep() const
{
	return Flight->Result;
}

TArray<UJetselectThrusterComponent*> UJetselectFlightComputerComponent::GetThrusters() const
{
	TArray<UJetselectThrusterComponent*> Result;
	for (const FSlot& Slot : Flight->Slots)
	{
		if (Slot.bOnShip && Slot.Thruster.IsValid())
		{
			Result.Add(Slot.Thruster.Get());
		}
	}
	return Result;
}

double UJetselectFlightComputerComponent::GetStoppingDistance() const
{
	jetselect::Ship Ship;
	TArray<UJetselectThrusterComponent*> Thrusters;
	const FBodyInstance* Body = DescribeShip(Ship, Thrusters);
	if (Body == nullptr)
	{
		return -1;
	}
	const FJetselectFlight& F = *Flight;
	const double DeltaTime = FMath::Max(GetWorld() ? GetWorld()->GetDeltaSeconds() : 0.0, 0.001);
	const USceneComponent* FramePart = FindMainPart(ReferenceFrame);
	const std::optional<Target> Around = F.Look(FramePart, F.FrameSampler, DeltaTime);
	const FlightOrder Order = MakeOrder(*Body, Around.has_value());
	Targets Seen;
	if (follows_target(Order.attitude))
	{
		Seen.attitude = F.Look(Command.AttitudeTarget.Get(), F.AttitudeSampler, DeltaTime);
	}
	const jetselect::StoppingEstimate Stop = stopping_estimate(Ship, ReadBody(*Body), Order, Seen, Around ? frame_of(*Around) : Frame());
	return jetselect::is_finite(Stop.distance) ? centimetres(Stop.distance) : -1;
}

FJetselectLayoutReport UJetselectFlightComputerComponent::GetLayoutReport()
{
	FJetselectFlight& F = *Flight;
	jetselect::Ship Ship;
	TArray<UJetselectThrusterComponent*> Thrusters;
	if (DescribeShip(Ship, Thrusters) == nullptr)
	{
		return FJetselectLayoutReport();
	}
	if (!F.bHasLayoutReport || !(F.AnalyzedShip == Ship))
	{
		F.LayoutReport = MakeLayoutReport(Ship, Thrusters);
		F.AnalyzedShip = Ship;
		F.bHasLayoutReport = true;
	}
	return F.LayoutReport;
}

FJetselectLayoutReport UJetselectFlightComputerComponent::MakeLayoutReport(const jetselect::Ship& Ship, const TArray<UJetselectThrusterComponent*>& Thrusters)
{
	const jetselect::LayoutReport In = jetselect::analyze(Ship);
	FJetselectLayoutReport Out;
	Out.Status = Convert(In.status);
	Out.ControllableAxes = In.controllable_axes;
	for (int32 Axis = 0; Axis < 3; ++Axis)
	{
		const std::size_t I = static_cast<std::size_t>(Axis);
		Out.ForcePositive[Axis] = In.force[I].positive;
		Out.ForceNegative[Axis] = In.force[I].negative;
		Out.TorquePositive[Axis] = In.torque[I].positive;
		Out.TorqueNegative[Axis] = In.torque[I].negative;
		Out.AccelerationPositive[Axis] = centimetres(In.linear_acceleration[I].positive);
		Out.AccelerationNegative[Axis] = centimetres(In.linear_acceleration[I].negative);
		Out.TurnAccelerationPositive[Axis] = In.angular_acceleration[I].positive / RadiansPerDegree;
		Out.TurnAccelerationNegative[Axis] = In.angular_acceleration[I].negative / RadiansPerDegree;
	}

	static const TCHAR* const Pushes[] = {TEXT("forward"), TEXT("right"), TEXT("up"), TEXT("backward"), TEXT("left"), TEXT("down")};
	static const TCHAR* const Turns[] = {TEXT("right side up"), TEXT("nose down"), TEXT("nose right"), TEXT("right side down"), TEXT("nose up"), TEXT("nose left")};
	for (const jetselect::LayoutIssue& Issue : In.issues)
	{
		const int32 Way = FMath::Clamp(Issue.axis, 0, 2) + (Issue.positive ? 0 : 3);
		switch (Issue.kind)
		{
		case jetselect::LayoutIssueKind::NoForce:
			Out.Issues.Add(FString::Printf(TEXT("Cannot push %s without also turning."), Pushes[Way]));
			break;
		case jetselect::LayoutIssueKind::NoTorque:
			Out.Issues.Add(FString::Printf(TEXT("Cannot turn %s without also pushing."), Turns[Way]));
			break;
		case jetselect::LayoutIssueKind::CriticalThruster:
			if (Issue.thruster < static_cast<std::size_t>(Thrusters.Num()))
			{
				Out.Issues.Add(FString::Printf(TEXT("Losing %s would lose control of some axis."), *Thrusters[static_cast<int32>(Issue.thruster)]->GetName()));
			}
			break;
		}
	}
	return Out;
}
