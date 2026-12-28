using UnrealBuildTool;

public class MaxNavigation : ModuleRules
{
    public MaxNavigation(ReadOnlyTargetRules Target) : base(Target)
    {
        SetupGameplayDebuggerSupport(Target);
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "NavigationSystem", "AIModule", "DeveloperSettings" });
        PrivateDependencyModuleNames.AddRange(new[] { "Navmesh", "TraceLog", "PhysicsCore", "RenderCore", "RHI" });
    }
}
