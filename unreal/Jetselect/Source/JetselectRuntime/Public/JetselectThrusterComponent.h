#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "JetselectTypes.h"

#include "JetselectThrusterComponent.generated.h"

/**
 * One thruster. Attach it to the ship where the force acts, with its X axis (the red arrow)
 * along the way it pushes the ship. The exhaust leaves the other way.
 *
 * The settings can be changed at any time, from C++ or Blueprint, and take effect on the next
 * physics step. A Jetselect Flight Computer on the same actor finds it by itself.
 */
UCLASS(ClassGroup = (Jetselect), meta = (BlueprintSpawnableComponent, DisplayName = "Jetselect Thruster"))
class JETSELECTRUNTIME_API UJetselectThrusterComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	UJetselectThrusterComponent();

	/** Hard cap on the force, N. Never exceeded. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Thruster", meta = (ClampMin = "0"))
	double MaxThrust = 0;

	/** Lowest force it can sustain while firing, N. Below this it is off. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Thruster", meta = (ClampMin = "0"))
	double MinThrust = 0;

	/** Full thrust or nothing. In-between values are averaged over time by pulsing. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Thruster")
	bool bOnOff = false;

	/** Fraction of full thrust per second that the throttle can move. Zero means instantly. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Thruster", meta = (ClampMin = "0"))
	double ThrottleRate = 0;

	/** m/s. If set, propellant use is reported. This is specific impulse times 9.80665. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Thruster", meta = (ClampMin = "0"))
	double ExhaustVelocity = 0;

	/** Clear this to take the thruster out of service. The others make up for it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Thruster")
	bool bThrusterEnabled = true;

	/** Jammed at full thrust and cannot be shut down. The others make up for it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Thruster", AdvancedDisplay)
	bool bStuckOn = false;

	/** Set this if the X axis points along the exhaust instead of along the push. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Thruster")
	bool bForwardIsExhaust = false;

	/**
	 * Read the position and direction again every tick, for engines on arms that move. Leave it
	 * off if you turn this component yourself to show the gimbal, or it would be counted twice.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Thruster", AdvancedDisplay)
	bool bFollowMotion = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gimbal")
	EJetselectGimbal Gimbal = EJetselectGimbal::Fixed;

	/** The axis it swings about, in this component's frame. Must not be along the thrust. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gimbal", meta = (EditCondition = "Gimbal == EJetselectGimbal::Hinge"))
	FVector HingeAxis = FVector(0, 1, 0);

	/** Degrees, at most zero. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gimbal", meta = (ClampMin = "-180", ClampMax = "0", EditCondition = "Gimbal == EJetselectGimbal::Hinge"))
	double HingeMin = -10;

	/** Degrees, at least zero. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gimbal", meta = (ClampMin = "0", ClampMax = "180", EditCondition = "Gimbal == EJetselectGimbal::Hinge"))
	double HingeMax = 10;

	/** Degrees it can tilt from its resting direction. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gimbal", meta = (ClampMin = "0", ClampMax = "90", EditCondition = "Gimbal == EJetselectGimbal::Cone"))
	double ConeAngle = 10;

	/** Degrees per second. Zero means it snaps instantly. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gimbal", meta = (ClampMin = "0", EditCondition = "Gimbal != EJetselectGimbal::Fixed"))
	double GimbalRate = 0;

	/** Thrust as a fraction of the cap, 0 to 1. Drive your exhaust effect with this. */
	UPROPERTY(BlueprintReadOnly, Transient, Category = "Thruster Output")
	double Throttle = 0;

	/** N. */
	UPROPERTY(BlueprintReadOnly, Transient, Category = "Thruster Output")
	double Thrust = 0;

	/** How far it has swivelled. Set this as the relative rotation of a nozzle mesh attached to
	 *  this component. Do not apply it to this component itself. */
	UPROPERTY(BlueprintReadOnly, Transient, Category = "Thruster Output")
	FRotator GimbalRotation = FRotator(0, 0, 0);

	/** kg/s, if ExhaustVelocity is set. */
	UPROPERTY(BlueprintReadOnly, Transient, Category = "Thruster Output")
	double PropellantFlow = 0;

	UPROPERTY(BlueprintReadOnly, Transient, Category = "Thruster Output")
	bool bAtLimit = false;

	/** Where this thruster rests in the world, ignoring any rotation you gave this component
	 *  since it was last captured. */
	FTransform GetRestTransform();

	/** Forget the captured rest pose, so that the current one is used from now on. */
	void ForgetRestTransform() { bHasRest = false; }

	void ClearOutputs();

	/** Goes up whenever any thruster appears, disappears or is attached elsewhere. Lets flight
	 *  computers notice cheaply. Game thread only. */
	static uint32 GetRegistryVersion();

	virtual void OnAttachmentChanged() override;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

private:
	FTransform RestRelative;
	bool bHasRest = false;
};
