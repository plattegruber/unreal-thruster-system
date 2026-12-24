#include "JetselectThrusterComponent.h"

namespace
{
	uint32 JetselectRegistryVersion = 1;
}

UJetselectThrusterComponent::UJetselectThrusterComponent()
{
	PrimaryComponentTick.bCanEverTick = false;
	RestRelative = FTransform::Identity;
}

uint32 UJetselectThrusterComponent::GetRegistryVersion()
{
	return JetselectRegistryVersion;
}

void UJetselectThrusterComponent::BeginPlay()
{
	Super::BeginPlay();
	bHasRest = false;
	GetRestTransform(); // remember it before anything starts animating
	++JetselectRegistryVersion;
}

void UJetselectThrusterComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	++JetselectRegistryVersion;
	ClearOutputs();
	Super::EndPlay(EndPlayReason);
}

void UJetselectThrusterComponent::OnAttachmentChanged()
{
	Super::OnAttachmentChanged();
	bHasRest = false;
	++JetselectRegistryVersion;
}

FTransform UJetselectThrusterComponent::GetRestTransform()
{
	const USceneComponent* Parent = GetAttachParent();
	if (bFollowMotion || !HasBegunPlay() || Parent == nullptr || IsUsingAbsoluteLocation() || IsUsingAbsoluteRotation())
	{
		return GetComponentTransform();
	}
	if (!bHasRest)
	{
		RestRelative = GetRelativeTransform();
		bHasRest = true;
	}
	return RestRelative * Parent->GetSocketTransform(GetAttachSocketName());
}

void UJetselectThrusterComponent::ClearOutputs()
{
	Throttle = 0;
	Thrust = 0;
	GimbalRotation = FRotator::ZeroRotator;
	PropellantFlow = 0;
	bAtLimit = false;
}
