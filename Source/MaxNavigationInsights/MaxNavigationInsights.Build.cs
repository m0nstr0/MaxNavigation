using UnrealBuildTool;

public class MaxNavigationInsights : ModuleRules
{
    public MaxNavigationInsights(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "TraceAnalysis", "TraceServices", "TraceInsights", "Slate", "SlateCore" });
    }
}
