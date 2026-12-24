#include "JetselectVisualizer.h"

#include "CanvasItem.h"
#include "CanvasTypes.h"
#include "Engine/Engine.h"
#include "GameFramework/Actor.h"
#include "PhysicsEngine/BodyInstance.h"
#include "SceneManagement.h"

#include "JetselectFlightComputerComponent.h"
#include "JetselectThrusterComponent.h"
#include "JetselectUnits.h"

namespace
{
	/** The flight computer in charge of a selected component, on its own actor or one it is attached to. */
	const UJetselectFlightComputerComponent* FindComputer(const UActorComponent* Component)
	{
		if (const UJetselectFlightComputerComponent* Computer = Cast<UJetselectFlightComputerComponent>(Component))
		{
			return Computer;
		}
		for (const AActor* Actor = Component ? Component->GetOwner() : nullptr; Actor; Actor = Actor->GetAttachParentActor())
		{
			if (const UJetselectFlightComputerComponent* Computer = Actor->FindComponentByClass<UJetselectFlightComputerComponent>())
			{
				return Computer;
			}
		}
		return nullptr;
	}

	void DrawThruster(UJetselectThrusterComponent& Thruster, double Length, FPrimitiveDrawInterface* PDI)
	{
		const FTransform Rest = Thruster.GetRestTransform();
		const FVector Location = Rest.GetLocation();
		const double Side = Thruster.bForwardIsExhaust ? -1 : 1;
		const FLinearColor Color = Thruster.bThrusterEnabled ? FLinearColor(1.0f, 0.45f, 0.1f) : FLinearColor(0.4f, 0.4f, 0.4f);

		// The arrow shows the push and ends at the thruster.
		const FVector Push = Rest.GetRotation().RotateVector(FVector(Side, 0, 0));
		DrawDirectionalArrow(PDI, FRotationMatrix::MakeFromX(Push) * FTranslationMatrix(Location - Push * Length), Color, static_cast<float>(Length), static_cast<float>(Length * 0.15), SDPG_Foreground);

		if (Thruster.Gimbal == EJetselectGimbal::Fixed)
		{
			return;
		}
		// Lines where the exhaust can go.
		const int32 Count = Thruster.Gimbal == EJetselectGimbal::Hinge ? 2 : 12;
		for (int32 Index = 0; Index < Count; ++Index)
		{
			FQuat Swivel;
			if (Thruster.Gimbal == EJetselectGimbal::Hinge)
			{
				Swivel = FQuat(Thruster.HingeAxis.GetSafeNormal(), FMath::DegreesToRadians(Index == 0 ? Thruster.HingeMin : Thruster.HingeMax));
			}
			else
			{
				const double Around = UE_DOUBLE_TWO_PI * Index / Count;
				Swivel = FQuat(FVector(0, FMath::Cos(Around), FMath::Sin(Around)), FMath::DegreesToRadians(Thruster.ConeAngle));
			}
			const FVector Limit = Rest.GetRotation().RotateVector(Swivel.RotateVector(FVector(Side, 0, 0)));
			PDI->DrawLine(Location, Location - Limit * Length, Color * 0.6f, SDPG_Foreground);
		}
	}
}

bool FJetselectVisualizer::ShouldShowForSelectedSubcomponents(const UActorComponent* Component)
{
	// The editor asks this for every component of a selected actor, and of its child actors. One
	// drawing covers the whole ship, so one component does it for all of them, unless a thruster
	// is selected and draws it anyway.
	const AActor* Actor = Component ? Component->GetOwner() : nullptr;
	if (Actor == nullptr || !Actor->IsSelectedInEditor())
	{
		return false;
	}
	const UActorComponent* Chosen = Actor->FindComponentByClass<UJetselectFlightComputerComponent>();
	TInlineComponentArray<const UJetselectThrusterComponent*> Thrusters(Actor);
	for (const UJetselectThrusterComponent* Thruster : Thrusters)
	{
		if (Thruster->IsSelectedInEditor())
		{
			return false;
		}
		Chosen = Chosen ? Chosen : Thruster;
	}
	return Component == Chosen;
}

void FJetselectVisualizer::DrawVisualization(const UActorComponent* Component, const FSceneView* View, FPrimitiveDrawInterface* PDI)
{
	const UJetselectFlightComputerComponent* Computer = FindComputer(Component);
	if (Computer == nullptr)
	{
		if (const UJetselectThrusterComponent* Alone = Cast<UJetselectThrusterComponent>(Component))
		{
			DrawThruster(*const_cast<UJetselectThrusterComponent*>(Alone), 100, PDI);
		}
		return;
	}

	jetselect::Ship Ship;
	TArray<UJetselectThrusterComponent*> Thrusters;
	const FBodyInstance* Body = Computer->DescribeShip(Ship, Thrusters);

	double Reach = 0;
	double Strongest = 0;
	for (const jetselect::Thruster& Thruster : Ship.thrusters)
	{
		Reach = FMath::Max(Reach, jetselect_unreal::centimetres(jetselect::length(Thruster.position - Ship.body.center_of_mass)));
		Strongest = FMath::Max(Strongest, Thruster.max_thrust);
	}
	const double Longest = FMath::Max(Reach * 0.5, 50.0);
	for (UJetselectThrusterComponent* Thruster : Thrusters)
	{
		// Square root, or attitude jets would vanish next to a main engine.
		const double Share = Strongest > 0 ? FMath::Sqrt(FMath::Clamp(Thruster->MaxThrust / Strongest, 0.0, 1.0)) : 0.5;
		DrawThruster(*Thruster, Longest * FMath::Max(Share, 0.2), PDI);
	}
	UJetselectThrusterComponent* Selected = const_cast<UJetselectThrusterComponent*>(Cast<UJetselectThrusterComponent>(Component));
	if (Selected && !Thrusters.Contains(Selected))
	{
		DrawThruster(*Selected, Longest * 0.2, PDI); // not on the ship's body
	}

	if (Body)
	{
		const FTransform World = Body->GetUnrealWorldTransform();
		const FVector Center = World.GetLocation() + World.GetRotation().RotateVector(jetselect_unreal::centimetres<FVector>(Ship.body.center_of_mass));
		DrawWireStar(PDI, Center, static_cast<float>(Longest * 0.2), FLinearColor::Yellow, SDPG_Foreground);
		for (UJetselectThrusterComponent* Thruster : Thrusters)
		{
			PDI->DrawLine(Center, Thruster->GetRestTransform().GetLocation(), FLinearColor(0.3f, 0.6f, 1.0f), SDPG_Foreground);
		}
	}
}

void FJetselectVisualizer::DrawVisualizationHUD(const UActorComponent* Component, const FViewport* Viewport, const FSceneView* View, FCanvas* Canvas)
{
	const UJetselectFlightComputerComponent* Computer = FindComputer(Component);
	if (Computer == nullptr)
	{
		return;
	}
	jetselect::Ship Ship;
	TArray<UJetselectThrusterComponent*> Thrusters;
	const bool bHasBody = Computer->DescribeShip(Ship, Thrusters) != nullptr;
	if (!bHasReport || !(Analyzed == Ship))
	{
		Report = bHasBody ? UJetselectFlightComputerComponent::MakeLayoutReport(Ship, Thrusters) : FJetselectLayoutReport();
		Analyzed = Ship;
		bHasReport = true;
	}

	double Y = 60;
	const auto Line = [Canvas, &Y](const FString& Text, const FLinearColor& Color)
	{
		FCanvasTextItem Item(FVector2D(20, Y), FText::FromString(Text), GEngine->GetSmallFont(), Color);
		Item.EnableShadow(FLinearColor::Black);
		Canvas->DrawItem(Item);
		Y += 16;
	};

	Line(FString::Printf(TEXT("Jetselect: %d thrusters, %.0f kg, %d of 6 axes controllable"), Thrusters.Num(), Ship.body.mass, Report.ControllableAxes), FLinearColor::White);
	if (!bHasBody)
	{
		Line(TEXT("No simulating body found: turn on Simulate Physics on the root mesh."), FLinearColor::Yellow);
		return;
	}
	if (Report.Status == EJetselectStatus::InvalidInput)
	{
		Line(TEXT("Something is set up wrong. Call Check Setup on the flight computer for the details."), FLinearColor::Yellow);
		return;
	}
	const TCHAR* const Names[] = {TEXT("X"), TEXT("Y"), TEXT("Z")};
	for (int32 Axis = 0; Axis < 3; ++Axis)
	{
		Line(FString::Printf(TEXT("%s  push +%.3g / -%.3g m/s2   turn +%.3g / -%.3g deg/s2"), Names[Axis],
			Report.AccelerationPositive[Axis] / 100, Report.AccelerationNegative[Axis] / 100,
			Report.TurnAccelerationPositive[Axis], Report.TurnAccelerationNegative[Axis]), FLinearColor::White);
	}
	constexpr int32 MostIssues = 12;
	for (int32 Index = 0; Index < FMath::Min(Report.Issues.Num(), MostIssues); ++Index)
	{
		Line(Report.Issues[Index], FLinearColor::Yellow);
	}
	if (Report.Issues.Num() > MostIssues)
	{
		Line(FString::Printf(TEXT("and %d more"), Report.Issues.Num() - MostIssues), FLinearColor::Yellow);
	}
}
