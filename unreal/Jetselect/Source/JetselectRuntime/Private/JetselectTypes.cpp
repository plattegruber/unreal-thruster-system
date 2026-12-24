#include "JetselectTypes.h"

#include "Modules/ModuleManager.h"

DEFINE_LOG_CATEGORY(LogJetselect);

IMPLEMENT_MODULE(FDefaultModuleImpl, JetselectRuntime)

bool FJetselectCommand::operator==(const FJetselectCommand& Other) const
{
	return Attitude == Other.Attitude && BodyAxis == Other.BodyAxis && Aim == Other.Aim
		&& Rotation == Other.Rotation && BodyRate == Other.BodyRate && BodyTorque == Other.BodyTorque
		&& AttitudeTarget == Other.AttitudeTarget && Translation == Other.Translation
		&& Location == Other.Location && Velocity == Other.Velocity && BodyForce == Other.BodyForce
		&& TranslationTarget == Other.TranslationTarget && TargetOffset == Other.TargetOffset
		&& ControlPoint == Other.ControlPoint && MaxSpeed == Other.MaxSpeed
		&& bAimMovesWithFrame == Other.bAimMovesWithFrame
		&& bLocationMovesWithFrame == Other.bLocationMovesWithFrame;
}
