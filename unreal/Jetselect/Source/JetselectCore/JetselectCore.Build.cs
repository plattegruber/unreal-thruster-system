using UnrealBuildTool;

// The engine-independent library, compiled as an ordinary module.
// tools/package_unreal.py copies its headers into Public/ and its sources into Private/Core/.
public class JetselectCore : ModuleRules
{
	public JetselectCore(ReadOnlyTargetRules Target) : base(Target)
	{
		// The library needs C++20, also in projects whose own standard is older.
		CppStandard = CppStandardVersion.Cpp20;

		// No engine headers are forced into the library, and its arithmetic is not
		// rearranged, so results match the standalone build.
		PCHUsage = PCHUsageMode.NoPCHs;
		FPSemantics = FPSemanticsMode.Precise;
		bEnableExceptions = false;
		bUseRTTI = false;

		PublicDependencyModuleNames.Add("Core");

		// The library marks its functions JETSELECT_API. UBT only makes up a macro for each
		// module's own name, and no module here is called "Jetselect", so JETSELECT_API is
		// free to be pointed at this module's export macro. That is why the plugin's main
		// module is JetselectRuntime: a module named Jetselect would redefine it.
		PublicDefinitions.Add("JETSELECT_API=JETSELECTCORE_API");

		// Every module must agree on this. package_unreal.py --max-thrusters changes it.
		PublicDefinitions.Add("JETSELECT_MAX_THRUSTERS=128");
	}
}
