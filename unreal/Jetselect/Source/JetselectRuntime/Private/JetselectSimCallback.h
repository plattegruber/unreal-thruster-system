// The part that runs on the physics thread, once per physics step.
//
// The game thread fills in an input every frame, just before physics starts. Chaos hands it over
// and keeps reusing the newest one, so with async physics a frame may cover no step or several.
#pragma once

#include "CoreMinimal.h"
#include "Chaos/SimCallbackObject.h"

#include "JetselectFlight.h"

namespace Chaos
{
	class FSingleParticlePhysicsProxy;
}

/** Another body, as the physics thread will see it. */
struct FJetselectTracked
{
	bool bValid = false;

	/** Set if the body is simulating. Then it is read directly, at the exact moment of the step. */
	Chaos::FSingleParticlePhysicsProxy* Proxy = nullptr;

	/** Otherwise, how it moved according to the game thread, at a moment in simulation time. */
	jetselect::BodyState Sampled;
	double SampleTime = 0;

	/** The component within the body. */
	jetselect::Vec3 Point;
	jetselect::Quat Rotation;
};

struct FJetselectSimInput : public Chaos::FSimCallbackInput
{
	bool bActive = false;
	bool bApply = true;
	Chaos::FSingleParticlePhysicsProxy* Proxy = nullptr;

	/** Changes when the thrusters are renumbered, which makes the solver's memory useless. */
	uint32 LayoutSerial = 0;
	uint32 CommandSerial = 0;

	jetselect::Ship Ship;
	jetselect_unreal::FlightOrder Order;
	FJetselectTracked AttitudeTarget;
	FJetselectTracked TranslationTarget;
	FJetselectTracked Frame;

	void Reset()
	{
		bActive = false;
		Proxy = nullptr;
		AttitudeTarget = FJetselectTracked();
		TranslationTarget = FJetselectTracked();
		Frame = FJetselectTracked();
	}
};

struct FJetselectSimOutput : public Chaos::FSimCallbackOutput
{
	bool bRan = false;
	uint32 LayoutSerial = 0;
	uint32 CommandSerial = 0;
	jetselect::StepResult Result;

	void Reset() { bRan = false; }
};

class FJetselectSimCallback : public Chaos::TSimCallbackObject<FJetselectSimInput, FJetselectSimOutput>
{
public:
	virtual FName GetFNameForStatId() const; // not marked override: older engines do not have it

private:
	virtual void OnPreSimulate_Internal() override;

	jetselect_unreal::FlightMemory Flight;
	jetselect_unreal::SpinWatch AttitudeSpin;
	jetselect_unreal::SpinWatch TranslationSpin;
	jetselect_unreal::SpinWatch FrameSpin;
	Chaos::FSingleParticlePhysicsProxy* LastProxy = nullptr;
	uint32 LastLayoutSerial = 0;
};
