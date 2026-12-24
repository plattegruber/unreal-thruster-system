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

	std::optional<Target> Resolve(const FJetselectTracked& Tracked, double Time)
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
			const BodyReading Reading = read_body(*Body);
			Result.body = Reading.state;
			Result.center_of_mass = Reading.mass.center_of_mass;
		}
		else
		{
			Result.body = carried_forward(Tracked.Sampled, Time - Tracked.SampleTime);
		}
		return Result;
	}

	Frame ResolveFrame(const FJetselectTracked& Tracked, double Time)
	{
		const std::optional<Target> Found = Resolve(Tracked, Time);
		if (!Found)
		{
			return Frame();
		}
		// The centre of mass, because that is the point that does not swing about if the body spins.
		const jetselect::TargetPoint Center = jetselect::guidance::point_on(Found->body, Found->center_of_mass, Found->center_of_mass);
		return Frame{Center.position, Center.velocity};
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
		Flight.memory = jetselect::Memory{};
		return;
	}
	if (Input->Proxy != LastProxy || Input->LayoutSerial != LastLayoutSerial)
	{
		Flight.memory = jetselect::Memory{};
		LastProxy = Input->Proxy;
		LastLayoutSerial = Input->LayoutSerial;
	}

	const double Time = GetSimTime_Internal();
	const BodyReading Self = read_body(*Body);
	Targets Seen;
	Seen.attitude = Resolve(Input->AttitudeTarget, Time);
	Seen.translation = Resolve(Input->TranslationTarget, Time);

	const jetselect::Wrench Net = fly(Flight, Input->Ship, Self, Input->Order, Seen, ResolveFrame(Input->Frame, Time), Dt);
	if (Input->bApply)
	{
		// Also keeps the body awake, which is why it happens even when the push is zero.
		push_body<Chaos::FVec3>(*Body, Self.state.orientation, Net);
	}

	FJetselectSimOutput& Output = GetProducerOutputData_Internal();
	Output.bRan = true;
	Output.LayoutSerial = Input->LayoutSerial;
	Output.CommandSerial = Input->CommandSerial;
	Output.Result = Flight.result;
}
