using UnrealBuildTool;

public class JetselectEditor : ModuleRules
{
	public JetselectEditor(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		FPSemantics = FPSemanticsMode.Precise;

		PrivateDependencyModuleNames.AddRange(new string[]
		{
			"Core",
			"CoreUObject",
			"Engine",
			"UnrealEd",
			"JetselectCore",
			"JetselectRuntime"
		});
	}
}
