# MaxNavigation

[Русский](README.ru.md) · Unreal Engine 5.9 · Win64

Enable the plugin, build the Editor target and set the following in your project's Config/DefaultEngine.ini. Restart UE. Keep your GameMode, World Settings, pawn and AI controller. Add MaxNavigation to Build.cs for direct C++ access.

```ini
[/Script/Engine.Engine]
NavigationSystemClassName=/Script/MaxNavigation.MaxNavigationSystem

[/Script/MaxNavigation.MaxNavigationData]
RuntimeGeneration=DynamicModifiersOnly
```

## Prepare a level

1. Open Tools → Max Navigation and shift-click a floor. Pick PointClass in the project settings or choose a class per point. Derive UMaxNavPointBase for game properties. Named targets use WaypointClass.
2. Inspect red markers and directed links. Preview shows the effect of replacing links. Rebuild all includes manual links. Clear the selection to edit the level policy and transitions. Export graph writes a text snapshot of properties and references to Saved/MaxNavigation.
3. Use Check setup. Save and reopen the level after adding the first graph. Ordinary maps retain Recast. Disabled systems, explicit overrides and saved providers are respected. Before replacing a saved mesh, make a copy and review agent settings.
4. For Hybrid and Recast add MaxNavigationVolume, choose the policy, Build Paths and Rebuild surface handoffs. The volume itself supplies the bounds. Higher priority wins, followed by nesting. A partial answer in Hybrid triggers the second provider. Review the permitted directions of each transition.
5. Use AI MoveTo, FindPathSync and FindPathAsync. UE selects the system from the world and project configuration. The game owns locomotion, avoidance and special link traversal. Detour Crowd requires a polygon corridor. Use Dynamic Obstacle and NavArea_Null for blockers. Disable duplicate simple links when a Smart Link controls access.

## Streaming

When the first point is added to a streamed level, save the persistent level as well. Its Include Streaming Levels flag reserves the provider before the first fragment is shown. With no point selected, edit Graph Agents and add directed Level Links on the persistent graph by From and To node GUID. Unloaded or duplicate identifiers disable the seam. Reopen after changing the participating agent mask.

A pure graph has no Detour polygon corridor. Async queries pin the graph and its matching traversal data together. Test custom smart-link permissions, collision at off-graph endpoints and non-rectangular zones for your game.

## Checks

Run Max.Navigation in Automation. Press P for Navigation. Use max.Nav.ErrorsOnly 1 and max.Nav.Floor in cm to isolate problem nodes. Run editor fixtures on disposable levels.

## Diagnostics and API

Select MaxNavigation in Gameplay Debugger and record Visual Logger with -EnableAILogging. Capture -trace=default,MaxNavigation -tracefile=run.utrace. Match world, agent and logical move across channels. For a standalone Insights build, install the plugin and dependencies in a source engine and enable the MaxNavigationInsights module for UnrealInsights before building that program. An installed viewer must load a matching program module to show the custom track.

Run `doxygen Docs/Doxyfile` in this directory, or `python Docs/render.py` for a dependency-free HTML header reference. Open Docs/html/index.html.

## Project extensions

The level owns editable points and links. UE can replace the navigation actor without losing the source. Each active agent profile queries a published graph on AMaxNavigationData. Set NavigationDataClass and SourceClass in the plugin settings to specialize the provider and the level records. Override BuildAnchorRules to publish immutable group data. Do not access actors from worker queries. Use a UNavigationQueryFilter for area costs and exclusions and the standard UPathFollowingComponent for movement. Check game-thread-only collision probes and owner-specific Smart Link permissions separately when using async requests.

Use Dynamic Modifiers Only or Dynamic for moving obstacles. The game thread reads UE's navigation octree. Each directed edge references a shared geometric segment. Standard and smart links retain their own direction, flags and base area. FMaxNavTraversalData stores disjoint area intervals in sparse pages of 64 segments. Changes to a modifier refresh the old and new bounds independently. Only changed pages are copied. FGraphAStar reads each interval in travel order and applies the caller’s filter, including fixed entry costs. The original shapes still serve endpoint connectors, projections and rays.

If a sphere defines a forbidden radius for the path centerline, add `MaxNavModifierTags::CenterlineSphere` to the `USphereComponent` before registration. The graph clips against the sphere in 3D without adding the agent radius. Other modifiers and Recast are unchanged. For blocked routes, the approach score includes the cost to reach each candidate and the estimated remaining cost.

### Measuring traversal

In an isolated PIE session with automation tests enabled, run `MaxNavigation.Benchmark A B` with the zero-based indices of two mutually linked waypoints across an open passage. The synthetic blocker is 25 × 150 × 260 cm, normal to X. The command temporarily changes navigation, invalidates affected paths and removes the blocker. Use a fresh session for gameplay tests.

Record the CPU trace channel. Inspect `MaxNavBench_Regular` and `MaxNavBench_Weighted` for 512 synchronous graph searches per case, after 32 warm-ups. `MaxNavBench_Close` and `MaxNavBench_Open` time 64 regional updates each, excluding component registration and octree flushing. Check the route signature, directed-edge mismatches, transitions and relocation checks in the log. `MaxNavigation_PublishChanges`, `MaxNavigation_GatherAreas` and `MaxNavigation_CompileIntervals` also run outside the benchmark.

## Engine query contract

Use FPathFindingQuery and FPathFindingResult through the navigation system. FMaxNavigationPath adds named anchors and traversal diagnostics. The standalone request, result, provider and planner APIs have been retired. FMaxNavPolicy::Resolve and BuildTransitions remain available. Each Hybrid attempt receives the original query flags and the remaining cost budget. A probe leaves PathInstanceToFill intact.

Use the standard EQS Simple Grid with navigation projection and Pathfinding. Pathing Grid and Pathfinding Batch read Recast polygons directly and need tiles. Max.Navigation.Enabled exercises projected points and dynamic exclusions without Recast tiles.
