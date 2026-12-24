#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"

#include "JetselectTypes.generated.h"

JETSELECTRUNTIME_API DECLARE_LOG_CATEGORY_EXTERN(LogJetselect, Log, All);

/** How a thruster can swivel. */
UENUM(BlueprintType)
enum class EJetselectGimbal : uint8
{
	Fixed,
	/** Swings about one axis. */
	Hinge,
	/** Tilts any way, up to an angle. */
	Cone
};

/** What gives way when the thrusters cannot deliver everything that was asked for. */
UENUM(BlueprintType)
enum class EJetselectPriority : uint8
{
	/** Keep pointing correctly, reduce acceleration. */
	TorqueFirst,
	/** Keep accelerating correctly, reduce turning. */
	ForceFirst,
	/** Scale both down together. */
	Balanced
};

/** How to choose when several thruster combinations give the same result. */
UENUM(BlueprintType)
enum class EJetselectObjective : uint8
{
	/** Spread the load. Thrusts vary smoothly. */
	Smooth,
	/** Least total thrust. Fewer thrusters fire, and they switch abruptly. */
	MinimumFuel
};

UENUM(BlueprintType)
enum class EJetselectStatus : uint8
{
	/** The request was delivered in full. */
	Ok,
	/** Thrusters are at their limits. The fractions say how much was delivered. */
	Saturated,
	/** This layout cannot produce part of the request at any thrust. */
	Underactuated,
	/** The solver stopped early. The output is valid but not optimal. */
	IterationLimit,
	/** Something about the ship or the command is wrong. Thrusters are off. See CheckSetup. */
	InvalidInput,
	/** No physics step has run, or the body is not simulating. Thrusters are off. */
	NotRunning
};

UENUM(BlueprintType)
enum class EJetselectAttitudeMode : uint8
{
	/** Ask for no torque. A spin continues. */
	Free,
	/** Stop turning. */
	Hold,
	/** Aim an axis of the ship along a world direction. */
	PointAlong,
	/** Aim an axis of the ship at a place. */
	PointAtPlace,
	/** Aim an axis of the ship at a component. */
	PointAtTarget,
	/** Take up a world rotation. */
	Orientation,
	/** Keep a rotation relative to a component, turning with it. */
	MatchTarget,
	/** Turn at a rate about the ship's own axes. */
	BodyRate,
	/** Raw torque about the ship's own axes. */
	BodyTorque
};

UENUM(BlueprintType)
enum class EJetselectTranslationMode : uint8
{
	/** Ask for no force. Motion continues. */
	Free,
	/** Travel at a velocity. */
	Velocity,
	/** Match a component's velocity. */
	MatchTarget,
	/** Arrive at a place. */
	GoToPlace,
	/** Arrive at a component and match its motion. */
	GoToTarget,
	/** Travel at a velocity along the ship's own axes. */
	BodyVelocity,
	/** Raw force along the ship's own axes. */
	BodyForce
};

/** The current orders. Lengths in cm, angles in degrees, forces in N and torques in N m. */
USTRUCT(BlueprintType)
struct JETSELECTRUNTIME_API FJetselectCommand
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Attitude")
	EJetselectAttitudeMode Attitude = EJetselectAttitudeMode::Free;

	/** The axis of the ship to aim, in the ship's own frame. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Attitude")
	FVector BodyAxis = FVector(1, 0, 0);

	/** Where to aim: a world direction, or a place, depending on the mode. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Attitude")
	FVector Aim = FVector(1, 0, 0);

	/** If Aim is a place, it is an offset from the reference frame actor along world axes, and travels with it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Attitude")
	bool bAimMovesWithFrame = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Attitude")
	FQuat Rotation = FQuat(0, 0, 0, 1);

	/** Degrees per second about the ship's own X, Y and Z axes, turning from X to Y about Z. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Attitude")
	FVector BodyRate = FVector(0, 0, 0);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Attitude")
	FVector BodyTorque = FVector(0, 0, 0);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Attitude")
	TObjectPtr<USceneComponent> AttitudeTarget = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Translation")
	EJetselectTranslationMode Translation = EJetselectTranslationMode::Free;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Translation")
	FVector Location = FVector(0, 0, 0);

	/** Relative to the reference frame, or along the ship's own axes, depending on the mode. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Translation")
	FVector Velocity = FVector(0, 0, 0);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Translation")
	FVector BodyForce = FVector(0, 0, 0);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Translation")
	TObjectPtr<USceneComponent> TranslationTarget = nullptr;

	/** Offset from the target, in the target's own frame. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Translation")
	FVector TargetOffset = FVector(0, 0, 0);

	/** The part of this ship that the translation applies to. Empty means its centre of mass. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Translation")
	TObjectPtr<USceneComponent> ControlPoint = nullptr;

	/** cm/s relative to the target. Zero means no limit. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Translation")
	double MaxSpeed = 0;

	/** Location is an offset from the reference frame actor along world axes, and travels with it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Translation")
	bool bLocationMovesWithFrame = false;

	bool operator==(const FJetselectCommand& Other) const;
	bool operator!=(const FJetselectCommand& Other) const { return !(*this == Other); }
};

/** How the current orders are going. */
USTRUCT(BlueprintType)
struct JETSELECTRUNTIME_API FJetselectReport
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	EJetselectStatus Status = EJetselectStatus::NotRunning;

	/** N, in the ship's own frame. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector RequestedForce = FVector(0, 0, 0);
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector AchievedForce = FVector(0, 0, 0);

	/** N m about the centre of mass, in the ship's own frame. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector RequestedTorque = FVector(0, 0, 0);
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector AchievedTorque = FVector(0, 0, 0);

	/** Share of the requested force and torque that was delivered, 0 to 1. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	double ForceFraction = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	double TorqueFraction = 0;

	/** Degrees, and degrees per second. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	double AngleError = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	double TurnRateError = 0;

	/** cm, and cm/s. Distance is zero for goals that only concern velocity. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	double Distance = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	double SpeedError = 0;

	/** Seconds, an estimate. Negative if unknown or never. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	double TimeToTurn = -1;
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	double TimeToArrive = -1;

	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	bool bAttitudeReached = false;
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	bool bTranslationReached = false;

	/** kg/s, all thrusters. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	double PropellantFlow = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	int32 SolverIterations = 0;
};

/** What the ship can do along each of its own axes. X, Y and Z hold the three axes. */
USTRUCT(BlueprintType)
struct JETSELECTRUNTIME_API FJetselectLayoutReport
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	EJetselectStatus Status = EJetselectStatus::NotRunning;

	/** 0 to 6. Six means the ship can push and turn every way. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	int32 ControllableAxes = 0;

	/** The largest force (N) without turning. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector ForcePositive = FVector(0, 0, 0);
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector ForceNegative = FVector(0, 0, 0);

	/** The largest torque (N m) without pushing. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector TorquePositive = FVector(0, 0, 0);
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector TorqueNegative = FVector(0, 0, 0);

	/** cm/s^2. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector AccelerationPositive = FVector(0, 0, 0);
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector AccelerationNegative = FVector(0, 0, 0);

	/** Degrees/s^2. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector TurnAccelerationPositive = FVector(0, 0, 0);
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	FVector TurnAccelerationNegative = FVector(0, 0, 0);

	/** Problems, in words. */
	UPROPERTY(BlueprintReadOnly, Category = "Jetselect")
	TArray<FString> Issues;
};
