#include "JetselectSimCallback.h"

#include "PBDRigidsSolver.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

namespace
{
	using namespace jetselect_unreal;

	Chaos::FRigidBodyHandle_Internal* MovingBody(Chaos::FSingleParticlePhysicsProxy* Proxy)
	{
		Chaos::FRigidBodyHandle_Internal* Body = Proxy ? Proxy->GetPhysicsThreadAPI() : nullptr;
		if (Body == nullptr)
		{
			return nullptr;
		}
		const Chaos::EObjectStateType State = Body->ObjectState();
		return State == Chaos::EObjectStateType::Dynamic || State == Chaos::EObjectStateType::Sleeping ? Body : nullptr;
	}

	std::optional<Target> Resolve(const FJetselectTracked& Tracked, double Time, double Dt, jetselect::Vec3 Fall, SpinWatch& Watch)
	{
		if (!Tracked.bValid)
		{
			return std::nullopt;
		}
		Target Result;
		Result.point = Tracked.Point;
		Result.rotation = Tracked.Rotation;
		if (Tracked.Proxy)
		{
			const Chaos::FRigidBodyHandle_Internal* Body = MovingBody(Tracked.Proxy);
			if (Body == nullptr)
			{
				return std::nullopt;
			}
			const BodyReading Read = read_body(*Body);
			Motion Moving = motion_of(Read);
			Moving.spin = Watch.see(Body, Moving.orientation, Moving.spin, Dt);
			const BodyReading Reading = with_motion(Read, Moving);
			Result.body = Reading.state;
			Result.center_of_mass = Reading.mass.center_of_mass;
		}
		else
		{
			Result.simulated = false;
			Result.body = carried_forward(Tracked.Sampled, Time - Tracked.SampleTime);
			Result.body.velocity = Result.body.velocity - Fall;
		}
		return Result;
	}

	Frame ResolveFrame(const FJetselectTracked& Tracked, double Time, double Dt, jetselect::Vec3 Fall, SpinWatch& Watch)
	{
		const std::optional<Target> Found = Resolve(Tracked, Time, Dt, Fall, Watch);
		return Found ? frame_of(*Found) : Frame();
	}
}

FName FJetselectSimCallback::GetFNameForStatId() const
{
	static const FLazyName StatName("FJetselectSimCallback");
	return StatName;
}

void FJetselectSimCallback::OnPreSimulate_Internal()
{
	const FJetselectSimInput* Input = GetConsumerInput_Internal();
	const double Dt = GetDeltaTime_Internal();
	if (Input == nullptr || Dt <= 0)
	{
		return;
	}

	Chaos::FRigidBodyHandle_Internal* Body = Input->bActive ? MovingBody(Input->Proxy) : nullptr;
	if (Body == nullptr)
	{
		Flight.forget();
		return;
	}
	if (Input->Proxy != LastProxy || Input->LayoutSerial != LastLayoutSerial)
	{
		Flight.forget();
		LastProxy = Input->Proxy;
		LastLayoutSerial = Input->LayoutSerial;
	}

	const double Time = GetSimTime_Internal();
	const jetselect::Vec3 Fall = shared_fall(*Body, Input->Order, Dt);
	Targets Seen;
	Seen.attitude = Resolve(Input->AttitudeTarget, Time, Dt, Fall, AttitudeSpin);
	Seen.translation = Resolve(Input->TranslationTarget, Time, Dt, Fall, TranslationSpin);
	const Frame Around = ResolveFrame(Input->Frame, Time, Dt, Fall, FrameSpin);
	fly_body<Chaos::FVec3, FQuat>(Flight, *Body, Input->Ship, Input->Order, Seen, Around, Dt, Input->bApply);

	FJetselectSimOutput& Output = GetProducerOutputData_Internal();
	Output.bRan = true;
	Output.LayoutSerial = Input->LayoutSerial;
	Output.CommandSerial = Input->CommandSerial;
	Output.Result = Flight.result;
}
