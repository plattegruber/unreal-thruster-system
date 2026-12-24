using UnrealBuildTool;

public class JetselectRuntime : ModuleRules
{
	public JetselectRuntime(ReadOnlyTargetRules Target) : base(Target)
	{
		CppStandard = CppStandardVersion.Cpp20;
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		// The library's inline maths is compiled here too, so use the same rules for it.
		FPSemantics = FPSemanticsMode.Precise;

		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core",
			"CoreUObject",
			"Engine",
			"JetselectCore"
		});

		// Adds Chaos and PhysicsCore with the same definitions the engine itself uses.
		SetupModulePhysicsSupport(Target);
	}
}
