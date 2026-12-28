# MaxNavigation

[Русский](README.ru.md) · Unreal Engine 5.9 · Win64

Place this repository in Plugins/MaxNavigation. Enable MaxNavigation in the project. Add MaxNavigation to the game module dependencies for C++. Build the Editor target and restart the editor.

## Route selection

To store points, derive your world settings from AMaxNavWorldSettings and select that class before creating a level. Existing Recast maps can keep their world settings. For example, create a UMaxNavPointBase subclass with an editable team or region field. Override RefreshRegion to populate it. Select PointClass in Project Settings → Plugins → Navigation or choose a different compatible class per point in Max Navigation mode. Named targets use WaypointClass.

Place points at the feet, inspect red markers, preview the link rebuild, then apply it. Rebuilding replaces manual links too. Set Mode and Priority at project scope, override them in World Settings or use AMaxNavigationVolume. Higher volume priority wins, then strict nesting. Avoid equal-priority overlaps. Recast and Hybrid need a NavMeshBoundsVolume over walkable collision. In Hybrid a partial path triggers a second search. Rebuild transitions with FMaxNavRoutePlanner::BuildTransitions and edit individual directions in World Settings.

Use Preview Route and Request Route from UMaxNavLibrary. Inputs are feet in world cm. Request Route accepts complete paths and returns the UE move ID, or zero on rejection. The native UE MoveTo keeps its registered navigation data. Use UMaxNavAsync for exact directed point searches with cancellation. Add Nav Link Proxy and make the smart link relevant for gameplay-controlled traversal. Remove a duplicate simple link when disabling the smart link should close the passage. Complete traversal through the proxy in your game.

Use a Dynamic Obstacle shape or NavModifierComponent and NavArea_Null for a hard block. For runtime mesh changes enable Dynamic or Dynamic Modifiers Only on Recast. Assign UMaxNavFollowingComponent to the AI controller path follower. Choose RVO, Detour Crowd for a valid mesh corridor, Custom with UMaxNavAvoidanceStrategy::Steer, or None. Only one strategy controls a move.

## Checks

Run Max.Navigation.World and Max.Navigation.Hybrid under Automation. Use a level with the supplied world settings. Max.Navigation.ModeDrag requires an editor viewport and -MaxNavEditFixture on a disposable map. Press P to show Navigation. Use max.Nav.ErrorsOnly 1 and max.Nav.Floor in cm to isolate problem nodes.

## Diagnostics and API

Select MaxNavigation in Gameplay Debugger and record Visual Logger with -EnableAILogging. Capture -trace=default,MaxNavigation,MaxAI -tracefile=run.utrace. Match world, agent and logical move across channels. For a standalone Insights build, install the plugin and dependencies in a source engine and enable the MaxNavigationInsights module for UnrealInsights before building that program. An installed viewer must load a matching program module to show the custom track.

Run `doxygen Docs/Doxyfile` in this directory, or `python Docs/render.py` for a dependency-free HTML header reference. Open Docs/html/index.html.
