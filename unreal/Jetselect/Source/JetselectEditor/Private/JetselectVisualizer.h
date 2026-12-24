#pragma once

#include "ComponentVisualizer.h"
#include "CoreMinimal.h"
#include "JetselectTypes.h"

#include "jetselect/jetselect.h"

/** Shows thrusters, lever arms and what the ship can do while a Jetselect component is selected. */
class FJetselectVisualizer : public FComponentVisualizer
{
public:
	virtual bool ShouldShowForSelectedSubcomponents(const UActorComponent* Component) override;
	virtual void DrawVisualization(const UActorComponent* Component, const FSceneView* View, FPrimitiveDrawInterface* PDI) override;
	virtual void DrawVisualizationHUD(const UActorComponent* Component, const FViewport* Viewport, const FSceneView* View, FCanvas* Canvas) override;

private:
	// The layout is only analysed again when the ship changes.
	jetselect::Ship Analyzed;
	FJetselectLayoutReport Report;
	bool bHasReport = false;
};
