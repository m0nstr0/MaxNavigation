#include "MaxNavAsync.h"
#include "MaxNavFollowingComponent.h"
#include "GameFramework/Character.h"
#include "MaxNavObstacles.h"
#include "MaxNavQuery.h"
#include "Engine/World.h"
#include "Misc/AutomationTest.h"
#include "Navigation/NavLinkProxy.h"
#include "NavLinkCustomComponent.h"

#if WITH_DEV_AUTOMATION_TESTS

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMaxNavigationWorldTest, "Max.Navigation.World", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FMaxNavigationWorldTest::RunTest(const FString& Params)
{
	auto* World = UWorld::CreateWorld(EWorldType::Game, false);
	if (!TestNotNull(TEXT("Scratch world"), World))
	{
		return false;
	}
	auto* Areas = World->GetSubsystem<UMaxNavObstacleSubsystem>();
	auto* Requests = World->GetSubsystem<UMaxNavAsync>();
	auto* Level = Cast<AMaxNavWorldSettings>(World->GetWorldSettings());
	if (!TestNotNull(TEXT("Obstacle registry"), Areas) || !TestNotNull(TEXT("Search service"), Requests) ||
	    !TestNotNull(TEXT("Use the sample project's world settings"), Level))
	{
		World->DestroyWorld(false);
		return false;
	}
	// Two stacked landings can have the same projected traffic. Only a
	// neighbour whose vertical extent overlaps this pawn should steer it.
	auto* Agent = World->SpawnActor<ACharacter>(FVector(0., 1000., 100.), FRotator::ZeroRotator);
	auto* Other = World->SpawnActor<ACharacter>(FVector(100., 1000., 100.), FRotator::ZeroRotator);
	if (TestNotNull(TEXT("Moving pawn"), Agent) && TestNotNull(TEXT("Neighbour"), Other))
	{
		auto* Strategy = NewObject<UMaxNavAvoidanceStrategy>();
		FMaxAvoidanceContext Context;
		Context.Feet = Agent->GetNavAgentLocation();
		Context.Desired = FVector(350., 0., 0.);
		Context.Radius = Agent->GetSimpleCollisionRadius();
		Context.Neighbours.Add(Other);
		const FVector Diverted = Strategy->Steer(Agent, Context);
		TestTrue(TEXT("Pass on the right without gaining speed"), Diverted.Y > 0. && Diverted.Size() < 350.01);
		Other->AddActorWorldOffset(FVector(0., 0., 400.));
		TestTrue(TEXT("No conflict across floors"), Strategy->Steer(Agent, Context).Equals(Context.Desired));
	}
	auto Make = [Level](int32 X)
	{
		auto* N = NewObject<UMaxNavPointBase>(Level, Level->PointBase());
		N->NodeId = FGuid::NewGuid();
		N->Location = FVector(X, 0., 0.);
		Level->NavigationPoints.Add(N);
		return N;
	};
	auto* A = Make(0);
	auto* B = Make(400);
	Level->NavigationMode = EMaxRouteMode::Waypoints;
	A->Links.Add(B);
	auto* First = World->SpawnActor<ATargetPoint>();
	auto* Second = World->SpawnActor<ATargetPoint>();
	const FVector Mid(200., 0., 50.);
	auto Route = [&](bool Reverse = false)
	{
		FMaxNavRequest Q{Reverse ? B->Location : A->Location, Reverse ? A->Location : B->Location};
		return FMaxNavRoutePlanner::Find(*World, Q);
	};
	TestTrue(TEXT("Directed forward link"), Route().bComplete);
	TestFalse(TEXT("No reverse shortcut"), Route(true).bComplete);
	Areas->Block(First, Mid, 75.f);
	Areas->Block(Second, Mid, 75.f);
	TestFalse(TEXT("Blocked"), Route().bComplete);
	TestTrue(TEXT("Outward escape"), !Areas->Test(FVector(210, 0, 0), B->Location, true));
	TestTrue(TEXT("No re-entry"), Areas->Test(B->Location, FVector(210, 0, 0), true));
	Areas->Release(First);
	TestFalse(TEXT("Second owner remains"), Route().bComplete);
	Areas->Release(Second);
	TestTrue(TEXT("Last owner released"), Route().bComplete);
	FMaxNavSnapshot Snapshot;
	TestTrue(TEXT("Valid immutable capture"), Snapshot.Capture(*Level));
	int32 Cancelled = 0;
	const auto Token = Requests->Request(Level, A->NodeId, B->NodeId, [&Cancelled](FMaxNavAnswer R)
	                                     { Cancelled += R.Status == EMaxNavCompletion::Cancelled ? 1 : 0; });
	Requests->Cancel(Token);
	Requests->Cancel(Token);
	TestEqual(TEXT("Single cancellation"), Cancelled, 1);
	A->Links.Reset();
	Requests->Invalidate(*Level);
	TestTrue(TEXT("Snapshot does not alias live links"), Snapshot.Graph.CanReach(0, 1));
	TestFalse(TEXT("Disconnected"), Route().bComplete);
	auto* Proxy = World->SpawnActor<ANavLinkProxy>();
	if (TestNotNull(TEXT("UE navigation link"), Proxy))
	{
		auto& Links = Proxy->PointLinks;
		Links.Reset();
		FNavigationLink Link;
		Link.Left = A->Location;
		Link.Right = B->Location;
		Link.Direction = ENavLinkDirection::LeftToRight;
		Links.Add(Link);
		TestTrue(TEXT("Simple link"), Route().bComplete);
		TestFalse(TEXT("Simple link directed"), Route(true).bComplete);
		Links.Reset();
		Proxy->bSmartLinkIsRelevant = true;
		Proxy->GetSmartLinkComp()->SetLinkData(A->Location, B->Location, ENavLinkDirection::LeftToRight);
		Proxy->SetSmartLinkEnabled(true);
		TestTrue(TEXT("Enabled smart link"), Route().bComplete);
		TestFalse(TEXT("Smart link directed"), Route(true).bComplete);
		Proxy->SetSmartLinkEnabled(false);
		TestFalse(TEXT("Disabled smart link"), Route().bComplete);
	}
	World->DestroyWorld(false);
	return true;
}
#endif
