#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Engine/EngineTypes.h"
#include "JetselectTypes.h"
#include "Templates/PimplPtr.h"

#include "JetselectFlightComputerComponent.generated.h"

class AActor;
class FPhysScene_Chaos;
class UJetselectThrusterComponent;
class UPrimitiveComponent;
struct FBodyInstance;
struct FJetselectFlight;

namespace jetselect
{
	struct Ship;
	struct StepResult;
}
namespace jetselect_unreal
{
	struct FlightOrder;
}

DECLARE_DYNAMIC_MULTICAST_DELEGATE(FJetselectArrivedSignature);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FJetselectSaturationSignature, bool, bSaturated);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FJetselectLayoutIssueSignature, const FJetselectLayoutReport&, Report);

/**
 * Flies a ship. Put one on an actor whose body simulates physics and that carries Jetselect
 * Thrusters, then tell it where to point and where to go. An order stays in force until replaced.
 *
 * Attitude orders and translation orders are separate: GoTo leaves the attitude order alone, and
 * PointAxisAt leaves the journey alone.
 *
 * Positions are in cm, speeds in cm/s, angles in degrees. Forces are in N and torques in N m.
 */
UCLASS(ClassGroup = (Jetselect), meta = (BlueprintSpawnableComponent, DisplayName = "Jetselect Flight Computer"))
class JETSELECTRUNTIME_API UJetselectFlightComputerComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UJetselectFlightComputerComponent();
	virtual ~UJetselectFlightComputerComponent() override;

	// ---- Setup ----

	/** Clear this to shut every thruster down. The current orders are kept. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect")
	bool bThrustersEnabled = true;

	/** Clear this to get the outputs without pushing the body, for example to apply them yourself. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect")
	bool bApplyForces = true;

	/** Call ConfigureBodyForSpace when play begins. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect")
	bool bConfigureBodyForSpace = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect")
	EJetselectPriority Priority = EJetselectPriority::TorqueFirst;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect")
	EJetselectObjective Objective = EJetselectObjective::Smooth;

	/** Share of the true braking ability to plan with. Lower brakes earlier. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect", meta = (ClampMin = "0.05", ClampMax = "1"))
	double AuthorityMargin = 0.8;

	/** Let the ship turn by itself when that helps the journey, for example to aim a main engine.
	 *  The attitude order is followed the rest of the time. Turn this on for a ship with one big
	 *  engine, or it will brake on its small jets alone. It does not turn by itself while it follows
	 *  a turn rate or a velocity along its own axes, as with SetPilotInput. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect")
	bool bTurnToBurn = false;

	/** Velocities are measured relative to this actor, for example a station that the whole scene
	 *  moves along with. That is its centre of mass if it simulates, and its root if not. Empty means
	 *  the world, also once the actor is destroyed. It is treated as coasting, and its axes stay those
	 *  of the world even if it spins. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect")
	TObjectPtr<AActor> ReferenceFrame = nullptr;

	/** cm/s^2, world axes. If your game pulls on the ship but not on what it flies to, for example
	 *  with its own gravity, put the acceleration here and the thrusters will work against it.
	 *  Nothing here applies it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect")
	FVector ExternalAcceleration = FVector(0, 0, 0);

	/** Degrees per second for turns that aim or take up a rotation. Zero means no limit. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect|Arrival", meta = (ClampMin = "0"))
	double MaxTurnRate = 0;

	/** How close counts as arrived: degrees, cm and cm/s. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect|Arrival", meta = (ClampMin = "0.001"))
	double AngleTolerance = 1;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect|Arrival", meta = (ClampMin = "0.001"))
	double PositionTolerance = 10;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect|Arrival", meta = (ClampMin = "0.001"))
	double VelocityTolerance = 1;

	/** Speed at full stick, cm/s, with flight assist on. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect|Pilot", meta = (ClampMin = "0"))
	double PilotMaxSpeed = 5000;

	/** Turn rate at full stick, degrees per second. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect|Pilot", meta = (ClampMin = "0"))
	double PilotMaxTurnRate = 45;

	/** On: the stick sets a speed, and letting go stops the ship. Off: the stick sets a push, and
	 *  letting go leaves it drifting. The turn stick sets a turn rate either way. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect|Pilot")
	bool bPilotFlightAssist = true;

	/** Draw every thruster's force while playing. Not available in shipping builds. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect|Debug")
	bool bDrawForces = false;

	/** Length of a drawn force, cm per N. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jetselect|Debug", meta = (ClampMin = "0"))
	double DrawScale = 0.01;

	/** Use this body instead of the actor's own. Bone matters for skeletal meshes only. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Setup")
	void SetPhysicsBody(UPrimitiveComponent* Component, FName Bone = NAME_None);

	/**
	 * Undo the engine defaults that break spaceflight, on the ship's body: turns off damping,
	 * gravity, sleeping and inertia conditioning, turns on gyroscopic torque, and raises the spin
	 * limit to at least 3600 degrees per second. Returns false if there is no body yet.
	 */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Setup")
	bool ConfigureBodyForSpace();

	/** Find the thrusters again and read where they are. Only needed after moving a thruster in
	 *  play. Attaching, detaching, adding and destroying are noticed without it. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Setup")
	void RefreshThrusters();

	/** Everything that looks wrong with the ship or its orders, in words. Empty means all is well. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Setup")
	TArray<FString> CheckSetup();

	// ---- Attitude orders ----

	/** Ask for no torque. A spin continues. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Attitude")
	void FreeAttitude();

	/** Stop turning. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Attitude")
	void HoldAttitude();

	/** Aim an axis of the ship, such as (1, 0, 0) for its nose, at a place in the world. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Attitude")
	void PointAxisAt(FVector BodyAxis, FVector WorldLocation);

	/** Aim an axis of the ship along a direction in the world. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Attitude")
	void PointAxisAlong(FVector BodyAxis, FVector WorldDirection);

	/** Keep an axis of the ship aimed at a component. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Attitude")
	void PointAxisAtComponent(FVector BodyAxis, USceneComponent* Target);

	/** Take up a rotation in the world. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Attitude")
	void SetTargetOrientation(FRotator WorldRotation);

	/** Take up a rotation relative to a component, and turn with it. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Attitude")
	void MatchOrientationOf(USceneComponent* Target, FRotator RelativeRotation);

	// ---- Translation orders ----

	/** Ask for no force. Motion continues. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Translation")
	void FreeTranslation();

	/** Travel at a velocity along world axes, relative to the reference frame. Zero stops the ship. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Translation")
	void SetTargetVelocity(FVector WorldVelocity);

	/** Match the velocity of a component, including the part that comes from its body's spin. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Translation")
	void MatchVelocityWith(USceneComponent* Target);

	/** Fly the centre of mass to a place in the world and stop there, also if the ReferenceFrame moves.
	 *  To stop at a place that moves with it, use GoToComponent on it, or SetCommand with
	 *  bLocationMovesWithFrame. MaxSpeed 0 means no limit.
	 *  Loading cargo moves the centre of mass, see GoToComponent. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Translation")
	void GoTo(FVector WorldLocation, double MaxSpeed = 0);

	/** Bring a part of this ship to a component and match its motion. Leave MyControlPoint empty to
	 *  use the centre of mass, but set it if the ship takes on cargo there, or the hull will move. The
	 *  offset is in the target's own frame. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Translation", meta = (AdvancedDisplay = "Offset"))
	void GoToComponent(USceneComponent* Target, USceneComponent* MyControlPoint = nullptr, double MaxSpeed = 0, FVector Offset = FVector::ZeroVector);

	// ---- Both at once ----

	/** Shut down and drift: no force, no torque. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Orders")
	void Coast();

	/** Keep the centre of mass at a fixed place relative to another actor's root, and the ship at a
	 *  fixed rotation, turning with it. If that root is a plain scene component with a simulating mesh
	 *  under it, relative to the mesh. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Orders")
	void HoldStation(AActor* Target, FVector Offset, FRotator RelativeRotation, double MaxSpeed = 0);

	/**
	 * Fly by hand. Both are along the ship's own axes, from -1 to 1, X forward, Y right, Z up.
	 * Rotation.X raises the right side, Rotation.Y lowers the nose, Rotation.Z turns the nose right.
	 * Stays in force, so send zeros when the stick is released, also before you give another order:
	 * GoTo or SetTargetVelocity replace the translation and leave the turn rate as it is.
	 */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Orders")
	void SetPilotInput(FVector Translation, FVector Rotation);

	/** Everything the functions above can do, and a few things they cannot. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Orders")
	void SetCommand(const FJetselectCommand& NewCommand);

	UFUNCTION(BlueprintPure, Category = "Jetselect|Orders")
	FJetselectCommand GetCommand() const { return Command; }

	// ---- Telemetry ----

	/** How the current orders are going, as of the last physics step. With async physics it takes a few
	 *  ticks until that knows of a new order. Until then nothing counts as reached and the times are
	 *  unknown, but the errors, the forces and the status are still those of the old one. */
	UFUNCTION(BlueprintPure, Category = "Jetselect|Telemetry")
	FJetselectReport GetReport() const { return Report; }

	/** What the ship can do along each axis. Worked out again only if the thrusters, the mass or the
	 *  settings changed, or if the ship moves and has thrusters with Follow Motion. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Telemetry")
	FJetselectLayoutReport GetLayoutReport();

	/** If the ship were told now to stop at a point ahead, with the attitude orders and bTurnToBurn as
	 *  they are: how far away that point has to be, in cm, for the ship not to fly past it. Measured
	 *  along its direction of travel, relative to the reference frame. Order GoTo, with MaxSpeed at
	 *  the present speed, when the point is still 1.1 times this far away. If the reference frame moves,
	 *  the point has to move with it, so order that stop with GoToComponent, or with SetCommand and
	 *  bLocationMovesWithFrame. -1 if the ship cannot stop. */
	UFUNCTION(BlueprintCallable, Category = "Jetselect|Telemetry")
	double GetStoppingDistance() const;

	/** The thrusters under this computer's control. */
	UFUNCTION(BlueprintPure, Category = "Jetselect|Telemetry")
	TArray<UJetselectThrusterComponent*> GetThrusters() const;

	/** The current orders have been carried out. Fires once for each order. */
	UPROPERTY(BlueprintAssignable, Category = "Jetselect|Telemetry")
	FJetselectArrivedSignature OnArrived;

	/** The thrusters have become, or stopped being, unable to deliver what is asked of them. */
	UPROPERTY(BlueprintAssignable, Category = "Jetselect|Telemetry")
	FJetselectSaturationSignature OnSaturationChanged;

	/** The thrusters changed, and now there is something the ship cannot do. */
	UPROPERTY(BlueprintAssignable, Category = "Jetselect|Telemetry")
	FJetselectLayoutIssueSignature OnLayoutIssue;

	// ---- C++ only, include jetselect/jetselect.h to use these ----

	/** The raw result of the last physics step, in SI units and the ship's own frame. */
	const jetselect::StepResult& GetLastStep() const;

	/** Describe the ship as it is now, playing or not. Lists the thrusters that are on its body, as
	 *  many as the solver takes, in the same order as in the ship. Returns the body, or null, in
	 *  which case the mass is missing and all thrusters count. */
	FBodyInstance* DescribeShip(jetselect::Ship& OutShip, TArray<UJetselectThrusterComponent*>& OutThrusters) const;

	static FJetselectLayoutReport MakeLayoutReport(const jetselect::Ship& Ship, const TArray<UJetselectThrusterComponent*>& Thrusters);

	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
	virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

private:
	UPROPERTY(ReplicatedUsing = OnRep_Command)
	FJetselectCommand Command;

	UPROPERTY(Transient)
	TObjectPtr<UPrimitiveComponent> ChosenBody = nullptr;

	FName ChosenBone;
	FJetselectReport Report;
	TPimplPtr<FJetselectFlight> Flight;

	UFUNCTION()
	void OnRep_Command();

	FBodyInstance* FindBody() const;
	void FindThrusters(TArray<UJetselectThrusterComponent*>& OutThrusters) const;
	void UpdateThrusters(FBodyInstance* Body);
	jetselect_unreal::FlightOrder MakeOrder(const FBodyInstance& Body, bool bHasFrame) const;
	void CheckOrder(const FBodyInstance& Body, TArray<FString>& Problems) const;
	void BeforePhysics(FPhysScene_Chaos* Scene, float DeltaTime);
	void ReadOutputs();
	void ClearOutputs();
};
