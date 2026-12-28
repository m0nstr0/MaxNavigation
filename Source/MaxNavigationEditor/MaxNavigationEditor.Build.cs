using UnrealBuildTool;

public class MaxNavigationEditor : ModuleRules
{
    public MaxNavigationEditor(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "MaxNavigation", "UnrealEd" });
        PrivateDependencyModuleNames.AddRange(new[] { "Slate", "SlateCore", "InputCore", "ApplicationCore", "EditorFramework", "ToolMenus", "LevelEditor", "PropertyEditor", "Settings", "Kismet", "BlueprintGraph", "NavigationSystem" });
    }
}
