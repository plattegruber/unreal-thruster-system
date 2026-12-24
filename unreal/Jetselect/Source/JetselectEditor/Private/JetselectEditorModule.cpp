#include "Editor/UnrealEdEngine.h"
#include "Modules/ModuleManager.h"
#include "UnrealEdGlobals.h"

#include "JetselectFlightComputerComponent.h"
#include "JetselectThrusterComponent.h"
#include "JetselectVisualizer.h"

class FJetselectEditorModule : public IModuleInterface
{
public:
	virtual void StartupModule() override
	{
		// The plugin loads this module after the engine is up, because the editor engine does not
		// exist before. It never does when cooking or running commandlets.
		if (GUnrealEd)
		{
			const TSharedPtr<FComponentVisualizer> Visualizer = MakeShared<FJetselectVisualizer>();
			for (const FName Name : {UJetselectFlightComputerComponent::StaticClass()->GetFName(), UJetselectThrusterComponent::StaticClass()->GetFName()})
			{
				GUnrealEd->RegisterComponentVisualizer(Name, Visualizer);
				Registered.Add(Name);
			}
			Visualizer->OnRegister();
		}
	}

	virtual void ShutdownModule() override
	{
		if (GUnrealEd)
		{
			for (const FName Name : Registered)
			{
				GUnrealEd->UnregisterComponentVisualizer(Name);
			}
		}
	}

private:
	TArray<FName> Registered;
};

IMPLEMENT_MODULE(FJetselectEditorModule, JetselectEditor)
