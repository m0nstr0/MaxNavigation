#include "MaxNavigationData.h"
#include "MaxNavigationSystem.h"
#include "MaxNavLevel.h"
#include "Misc/AutomationTest.h"
#include "Engine/Level.h"
#include "GameFramework/WorldSettings.h"
#include "AIController.h"
#include "EnvironmentQuery/EnvQuery.h"
#include "EnvironmentQuery/EnvQueryManager.h"
#include "EnvironmentQuery/EnvQueryOption.h"
#include "EnvironmentQuery/Generators/EnvQueryGenerator_SimpleGrid.h"
#include "EnvironmentQuery/Tests/EnvQueryTest_Pathfinding.h"
#include "Components/BoxComponent.h"
#include "Components/SphereComponent.h"
#include "NavAreas/NavArea_Obstacle.h"
#include "NavAreas/NavArea_Null.h"
#include "Components/CapsuleComponent.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "GameFramework/Character.h"
#include "Navigation/PathFollowingComponent.h"
#include "UObject/Package.h"

#if WITH_DEV_AUTOMATION_TESTS
namespace
{
// This transient world has no game instance or frame loop. Drive the two stock
// components at a fixed rate and require a successful completion, not just idle.
bool FollowStockMove(AAIController& Controller, ACharacter& Pawn, const FVector& Goal)
{
	auto* Follower = Controller.GetPathFollowingComponent();
	auto* Movement = Pawn.GetCharacterMovement();
	bool bArrived = false;
	const auto Handle = Follower->OnRequestFinished.AddLambda(
		[&bArrived](FAIRequestID, const FPathFollowingResult& Result) { bArrived = Result.IsSuccess(); });
	Movement->SetMovementMode(MOVE_Walking);
	constexpr float Step = 1.f / 60.f;
	for (int32 Frame = 0; Frame < 240 && Follower->GetStatus() != EPathFollowingStatus::Idle; ++Frame)
	{
		Follower->TickComponent(Step, LEVELTICK_All, &Follower->PrimaryComponentTick);
		Movement->TickComponent(Step, LEVELTICK_All, &Movement->PrimaryComponentTick);
	}
	Follower->OnRequestFinished.Remove(Handle);
	const FVector Feet = Movement->GetActorFeetLocation();
	UE_LOG(LogTemp, Display, TEXT("ENABLE_PROBE arrival=%d feet=%s"), bArrived, *Feet.ToString());
	return bArrived && FVector::Dist(Feet, Goal) < 60.0;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMaxNavIntegrationTest, "Max.Navigation.Enabled", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FMaxNavIntegrationTest::RunTest(const FString& Params)
{
	for (int32 Case = 0; Case <= 6; ++Case)
	{
		const bool bMarked = Case != 0 && Case != 4;
		const bool bDeferred = Case == 2;
		const bool bOff = Case == 3;
		const bool bUseGraph = bMarked && !bOff && Case != 5;
		UWorld::InitializationValues Options;
		Options.CreateNavigation(!bDeferred).CreateAISystem(Case == 1).AllowAudioPlayback(false).ShouldSimulatePhysics(false);
		UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr, true, ERHIFeatureLevel::Num, &Options, true);
		auto* WS = World->GetWorldSettings();
		auto* Original = WS->GetNavigationSystemConfig();
		TestTrue(TEXT("Standard world settings"), WS != nullptr);
		if (bMarked)
		{
			auto* Level = World->PersistentLevel.Get();
			auto* Graph = UMaxNavigationSourceData::Edit(*Level, UMaxNavigationSourceData::StaticClass());
			Graph->NavigationMode = EMaxRouteMode::Waypoints;
			if (Case == 6)
			{
				// Only the second profile opts in. The default profile must keep Recast.
				Graph->GraphAgents.Empty();
				Graph->GraphAgents.Set(1);
			}
			for (FVector Feet : {FVector::ZeroVector, FVector(77, 12, 3), FVector(500, 0, 0)})
			{
				auto* P = NewObject<UMaxNavPointBase>(Graph);
				P->Location = Feet;
				Graph->NavigationPoints.Add(P);
			}
			Graph->NavigationPoints[0]->Links.Add(Graph->NavigationPoints[1]);
			Graph->NavigationPoints[1]->Links.Add(Graph->NavigationPoints[2]);
		}
		if (bOff)
		{
			WS->SetNavigationSystemConfigOverride(NewObject<UNullNavSysConfig>(WS));
		}
		if (Case == 5)
		{
			auto* Override = DuplicateObject<UNavigationSystemConfig>(Original, WS);
			Override->NavigationSystemClass = FSoftClassPath(UNavigationSystemV1::StaticClass());
			WS->SetNavigationSystemConfigOverride(Override);
		}
		const bool bWasDirty = World->GetPackage()->IsDirty();
		World->InitWorld(Options);
		World->UpdateWorldComponents(false, false);
		if (bDeferred)
		{
			FNavigationSystem::AddNavigationSystemToWorld(*World, FNavigationSystemRunMode::GameMode, nullptr, false);
		}
		auto* System = FNavigationSystem::GetCurrent<UNavigationSystemV1>(World);
		const bool bChangedDirty = World->GetPackage()->IsDirty() != bWasDirty;
		TestFalse(TEXT("No change to dirty flag"), bChangedDirty);
		TestTrue(TEXT("Engine-configured class stays intact"), Original && Original->NavigationSystemClass.ResolveClass() == UMaxNavigationSystem::StaticClass());
		TestTrue(TEXT("Expected world provider"), bOff ? !System : (System && System->GetClass() == (Case != 5 ? UMaxNavigationSystem::StaticClass() : UNavigationSystemV1::StaticClass())));
		ANavigationData* Data = nullptr;
		bool bSentinel = false;
		if (System && !System->GetSupportedAgents().IsEmpty())
		{
			const auto Agent = System->GetSupportedAgents()[0];
			TestTrue(TEXT("Correct agent class"), (bUseGraph && Case != 6) ? Agent.GetNavDataClass<ANavigationData>()->IsChildOf(AMaxNavigationData::StaticClass()) : Agent.GetNavDataClass<ANavigationData>() == ARecastNavMesh::StaticClass());
			if (bUseGraph && Case != 6)
			{
				// Test UE automatic creation with no ARecastNavMesh or bounds present.
				FNavigationSystem::AddNavigationSystemToWorld(*World, FNavigationSystemRunMode::GameMode);
				Data = System->GetDefaultNavDataInstance(FNavigationSystem::DontCreate);
				TestTrue(TEXT("Registered derived Recast provider"), Data && Data->IsA<AMaxNavigationData>());
				if (Data)
				{
					FPathFindingQuery Query(WS, *Data, FVector::ZeroVector, FVector(500, 0, 0));
					Query.SetAllowPartialPaths(false);
#if WITH_EDITOR
					// A scripted property edit with no mode or region volume must affect the next query.
					if (Case == 1)
					{
						auto* Source = UMaxNavigationSourceData::Find(World);
						Source->NavigationMode = EMaxRouteMode::Hybrid;
						Source->HybridPriority = EMaxRoutePriority::RecastFirst;
						FPropertyChangedEvent Edit(FindFProperty<FProperty>(Source->GetClass(), GET_MEMBER_NAME_CHECKED(UMaxNavigationSourceData, HybridPriority)));
						Source->PostEditChangeProperty(Edit);
						const auto Switched = System->FindPathSync(Agent, Query);
						auto* Route = Switched.Path ? Switched.Path->CastPath<FMaxNavigationPath>() : nullptr;
						TestTrue(TEXT("No surface tiles, Recast-first policy falls back immediately"), Route && Route->bFallback);
						Source->NavigationMode = EMaxRouteMode::Waypoints;
						Source->HybridPriority = EMaxRoutePriority::Inherit;
						Source->PostEditChangeProperty(Edit);
					}
#endif
					// Editing graph policy invalidates old routes. Acquire the active path after the edit.
					const auto Path = System->FindPathSync(Agent, Query);
					bSentinel = Path.IsSuccessful() && Path.Path && Path.Path->GetPathPoints().Num() == 3 && Path.Path->GetPathPoints()[1].Location == FVector(77, 12, 3);
					TestTrue(TEXT("Sync dispatch"), bSentinel);
					int32 Visited = 0;
					auto Probe = Query;
					Probe.SetPathInstanceToUpdate(Path.Path);
					TestTrue(TEXT("TestPathSync finds the directed endpoint"), System->TestPathSync(Probe, EPathFindingMode::Regular, &Visited));
					TestTrue(TEXT("Probe visits nodes without rewriting supplied path"), Visited > 0 && Path.Path && Path.Path->GetPathPoints().Num() == 3);
					Probe.CostLimit = 25.;
					TestFalse(TEXT("Cost-limited existence query"), System->TestPathSync(Probe));
					TestTrue(TEXT("Rejected probe leaves active path ready"), Path.Path && Path.Path->IsValid());
					UEnvQuery* GridQuery = nullptr;
					auto* Manager = UEnvQueryManager::GetCurrent(World);
					auto GridHasEndpoint = [&]()
					{
						if (!Manager || !GridQuery)
						{
							return false;
						}
						const auto Answer = Manager->RunInstantQuery(FEnvQueryRequest(GridQuery, WS), EEnvQueryRunMode::AllMatching);
						TArray<FVector> Locations;
						if (Answer && Answer->IsSuccessful())
						{
							Answer->GetAllAsLocations(Locations);
						}
						return Locations.ContainsByPredicate([&](const FVector& Item) { return Item.Equals(Query.EndLocation, 1.); });
					};
					if (Case == 1)
					{
						TestNotNull(TEXT("Stock EQS manager"), Manager);
						GridQuery = NewObject<UEnvQuery>(World);
						auto* Option = NewObject<UEnvQueryOption>(GridQuery);
						GridQuery->GetOptionsMutable().Add(Option);
						auto* Grid = NewObject<UEnvQueryGenerator_SimpleGrid>(GridQuery);
						Grid->GridSize.DefaultValue = 500.f;
						Grid->SpaceBetween.DefaultValue = 250.f;
						Grid->ProjectionData.TraceMode = EEnvQueryTrace::Navigation;
						Option->Generator = Grid;
						auto* Exists = NewObject<UEnvQueryTest_Pathfinding>(GridQuery);
						Exists->TestPurpose = EEnvTestPurpose::Filter;
						Exists->BoolValue.DefaultValue = true;
						Option->Tests.Add(Exists);
						TestTrue(TEXT("Stock EQS projected grid reaches endpoint without tiles"), GridHasEndpoint());
					}
					TestEqual(TEXT("No active tiles"), CastChecked<ARecastNavMesh>(Data)->GetNumActiveTiles(), 0);
					FPathFindingQuery Back(WS, *Data, FVector(500, 0, 0), FVector::ZeroVector);
					TestFalse(TEXT("No reverse probe"), System->TestPathSync(Back));
					TestFalse(TEXT("No reverse path"), System->FindPathSync(Agent, Back).IsSuccessful());
					auto Done = MakeShared<int32>(0);
					auto Callback = FNavPathQueryDelegate::CreateLambda([Done](uint32 Id, ENavigationQueryResult::Type Status, FNavPathSharedPtr Answer)
					                                                    { *Done = IsInGameThread() && Status == ENavigationQueryResult::Success && Answer && Answer->GetPathPoints().Num() == 3 && Answer->GetPathPoints()[1].Location == FVector(77, 12, 3) ? 1 : -1; });
					System->FindPathAsync(Agent, Query, Callback);
					for (int32 Step = 0; Step < 100 && !*Done; ++Step)
					{
						System->Tick(.016f);
						FPlatformProcess::Sleep(.002f);
					}
					TestEqual(TEXT("Stock async round trip"), *Done, 1);
					UE_LOG(LogTemp, Display, TEXT("PROBE_GRAPH case=%d tiles=%d async=%d"), Case, CastChecked<ARecastNavMesh>(Data)->GetNumActiveTiles(), *Done);
					auto* Network = CastChecked<AMaxNavigationData>(Data);
					auto Flush = [&] { System->ProcessPendingOctreeUpdates(); Network->RefreshGraph(); };
					const FVector Blocker(290, 6, 52);
					auto* Barrier = NewObject<USphereComponent>(WS);
					Barrier->InitSphereRadius(45.f);
					Barrier->SetCollisionEnabled(ECollisionEnabled::NoCollision);
					Barrier->SetWorldLocation(Blocker);
					Barrier->bDynamicObstacle = true;
					Barrier->SetAreaClassOverride(UNavArea_Null::StaticClass());
					Barrier->SetCanEverAffectNavigation(true);
					Barrier->RegisterComponent();
					Flush();
					TestFalse(TEXT("TestPathSync obeys dynamic obstacle"), System->TestPathSync(Query));
					if (GridQuery)
					{
						TestFalse(TEXT("Stock EQS rejects obstructed route"), GridHasEndpoint());
					}
					TestFalse(TEXT("Dynamic exclusion changes the directed path"), System->FindPathSync(Agent, Query).IsSuccessful());
					Barrier->DestroyComponent();
					Flush();
					if (GridQuery)
					{
						TestTrue(TEXT("Stock EQS reopens after obstacle removal"), GridHasEndpoint());
					}
					TestTrue(TEXT("Released exclusion restores the path"), System->FindPathSync(Agent, Query).IsSuccessful());
					// Two filters on one provider must not change one another or rebuild topology.
					auto* Zone = NewObject<USphereComponent>(WS);
					Zone->InitSphereRadius(45.f);
					Zone->SetCollisionEnabled(ECollisionEnabled::NoCollision);
					Zone->SetWorldLocation(Blocker);
					Zone->bDynamicObstacle = true;
					Zone->SetAreaClassOverride(UNavArea_Obstacle::StaticClass());
					Zone->SetCanEverAffectNavigation(true);
					Zone->RegisterComponent();
					Flush();
					const int32 AreaId = Data->GetAreaID(UNavArea_Obstacle::StaticClass());
					TestTrue(TEXT("Registered weighted area"), AreaId >= 0 && AreaId < 64);
					if (AreaId >= 0 && AreaId < 64)
					{
						const uint32 Revision = CastChecked<AMaxNavigationData>(Data)->GetLinkRevision();
						auto Allow = Data->GetDefaultQueryFilter()->GetCopy();
						Allow->SetAreaCost(uint8(AreaId), 2.f);
						auto Deny = Allow->GetCopy();
						Deny->SetExcludedArea(uint8(AreaId));
						FPathFindingQuery Restricted = Query;
						Restricted.QueryFilter = Deny;
						TestFalse(TEXT("Filter forbids crossing"), System->FindPathSync(Agent, Restricted).IsSuccessful());
						Restricted.QueryFilter = Allow;
						auto Weighted = System->FindPathSync(Agent, Restricted);
						TestTrue(TEXT("Custom cost applies only to intersecting edge"), Weighted.IsSuccessful() &&
							Weighted.Path->GetCost() > 580. && Weighted.Path->GetCost() < 800.);
						TestEqual(TEXT("Queries reuse published graph"), CastChecked<AMaxNavigationData>(Data)->GetLinkRevision(), Revision);
					}
					Zone->DestroyComponent();
					CastChecked<AMaxNavigationData>(Data)->RefreshGraph();
					auto* FloorOwner = World->SpawnActor<AActor>();
					auto* Floor = NewObject<UBoxComponent>(FloorOwner);
					FloorOwner->SetRootComponent(Floor);
					Floor->SetBoxExtent(FVector(1100, 800, 30));
					Floor->SetCollisionProfileName(TEXT("BlockAll"));
					Floor->SetWorldLocation(FVector(0, 0, -30));
					Floor->RegisterComponent();
					auto* Pawn = World->SpawnActor<ACharacter>();
					auto* Controller = World->SpawnActor<AAIController>();
					if (TestNotNull(TEXT("Stock character"), Pawn) && TestNotNull(TEXT("Stock controller"), Controller))
					{
						Pawn->SetActorLocation(FVector(0, 0, Pawn->GetCapsuleComponent()->GetScaledCapsuleHalfHeight()));
						Controller->Possess(Pawn);
						FNavPathSharedPtr Selected;
						const FVector Goal(500, 0, 0);
						FAIMoveRequest Move(Goal);
						Move.SetProjectGoalLocation(true).SetUsePathfinding(true).SetAllowPartialPath(false);
						auto Request = Controller->MoveTo(Move, &Selected);
						// Floor clearance can insert a short connector from the pawn to the first node.
						const bool bMove = Request.Code == EPathFollowingRequestResult::RequestSuccessful && Selected &&
							Selected->GetPathPoints().ContainsByPredicate([](const auto& Point)
							{ return Point.Location.Equals(FVector(77, 12, 3), .1); });
						TestTrue(TEXT("Standard controller move dispatch"), bMove);
						UE_LOG(LogTemp, Display, TEXT("ENABLE_PROBE MoveTo case=%d follower=%s status=%d sentinel=%d"), Case,
						       *GetNameSafe(Controller->GetPathFollowingComponent()->GetClass()), int32(Request.Code), bMove);
						TestTrue(TEXT("Standard character reaches the goal"), bMove && FollowStockMove(*Controller, *Pawn, Goal));
						Controller->StopMovement();
					}

					// Exercise UE streaming notifications independently of package loading.
					auto* Provider = CastChecked<AMaxNavigationData>(Data);
					auto* Main = UMaxNavigationSourceData::Find(World);
					Main->bIncludeStreamingLevels = true;
					auto* Chunk = NewObject<ULevel>(World);
					auto* Extra = UMaxNavigationSourceData::Edit(*Chunk, UMaxNavigationSourceData::StaticClass());
					auto* End = NewObject<UMaxNavPointBase>(Extra);
					End->Location = FVector(8000, 0, 0);
					Extra->NavigationPoints.Add(End);
					End->NodeId = FGuid::NewGuid();
					Main->NavigationPoints.Last()->NodeId = FGuid::NewGuid();
					auto& Seam = Main->LevelLinks.AddDefaulted_GetRef();
					Seam.From = Main->NavigationPoints.Last()->NodeId;
					Seam.To = End->NodeId;
					FPathFindingQuery ToStream(WS, *Data, FVector::ZeroVector, End->Location);
					ToStream.SetAllowPartialPaths(false);
					Provider->OnStreamingLevelAdded(Chunk, World);
					TestTrue(TEXT("Route into newly visible graph"), System->FindPathSync(Agent, ToStream).IsSuccessful());
					Provider->OnStreamingLevelRemoved(Chunk, World);
					TestFalse(TEXT("Removed graph no longer reachable"), System->FindPathSync(Agent, ToStream).IsSuccessful());
					Main->LevelLinks.Reset();
				}
			}
		}
		UE_LOG(LogTemp, Display, TEXT("ENABLE_PROBE case=%d marked=%d deferred=%d disabled=%d system=%s data=%s dispatch=%d dirtyChanged=%d"),
		       Case, bMarked, bDeferred, bOff, *GetNameSafe(System), *GetNameSafe(Data), bSentinel, bChangedDirty);
		World->DestroyWorld(false);
	}
	return !HasAnyErrors();
}
#endif
