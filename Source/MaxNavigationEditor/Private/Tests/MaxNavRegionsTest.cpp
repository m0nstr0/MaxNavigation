#include "MaxNavQuery.h"
#include "MaxNavObstacles.h"
#include "ActorFactories/ActorFactory.h"
#include "Builders/CubeBuilder.h"
#include "Engine/World.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS
namespace
{
/** Two bounded test providers isolate portal selection from the Recast generator. */
struct FTestFloorProvider final : IMaxNavPathProvider
{
	explicit FTestFloorProvider(bool Mesh) : bMesh(Mesh)
	{
	}

	bool bMesh;

	bool ProjectFloor(const FVector& In, FVector& Out) const override
	{
		Out = In;
		return bMesh;
	}

	FMaxNavResult Search(const FMaxNavRequest& Request) const override
	{
		FMaxNavResult R;
		R.Points.Emplace(Request.Start);
		R.Points.Emplace(Request.Goal);
		R.bComplete = true;
		R.Cost = FVector::Distance(Request.Start, Request.Goal);
		R.bUsedRecast = bMesh;
		return R;
	}
};
} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMaxNavRegionsTest, "Max.Navigation.Regions", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FMaxNavRegionsTest::RunTest(const FString& Parameters)
{
	auto* World = UWorld::CreateWorld(EWorldType::Game, false);
	if (!TestNotNull(TEXT("Scratch world"), World))
	{
		return false;
	}
	auto* Level = UMaxNavigationSourceData::Edit(*World->PersistentLevel);
	if (!TestNotNull(TEXT("World settings"), Level))
	{
		World->DestroyWorld(false);
		return false;
	}
	Level->NavigationMode = EMaxRouteMode::Waypoints;
	auto* Node = NewObject<UMaxNavPointBase>(Level, Level->PointBase());
	Node->NodeId = FGuid::NewGuid();
	Node->Location = FVector(500., 0., 0.);
	Level->NavigationPoints.Add(Node);
	auto Volume = [&](float X, float Width, EMaxRouteMode Mode)
	{
		auto* V = World->SpawnActor<AMaxNavigationVolume>();
		auto* Builder = NewObject<UCubeBuilder>();
		Builder->X = Width;
		Builder->Y = Width;
		Builder->Z = Width;
		UActorFactory::CreateBrushForVolumeActor(V, Builder);
		V->SetActorLocation(FVector(X, 0., 0.));
		V->Mode = Mode;
		return V;
	};
	auto* Surface = Volume(800.f, 900.f, EMaxRouteMode::Recast);
	auto* Seam = Volume(500.f, 200.f, EMaxRouteMode::Hybrid);
	TestTrue(TEXT("Nested rule"), FMaxNavRoutePlanner::Resolve(*World, Node->Location).Region == Seam);
	Surface->VolumePriority = 1;
	TestTrue(TEXT("Priority before nesting"), FMaxNavRoutePlanner::Resolve(*World, Node->Location).Region == Surface);
	Surface->VolumePriority = 0;
	// Only the common region admits both providers. The level default covers the left end.
	Surface->SetActorLocation(FVector(850., 0., 0.));
	Seam->VolumePriority = 1;
	FMaxNavRequest Q{FVector::ZeroVector, FVector(1000., 0., 0.)};
	FTestFloorProvider Graph(false), Mesh(true);
	auto Route = [&]()
	{ return FMaxNavRoutePlanner::FindWithProviders(*World, Q, Graph, Mesh); };
	TestFalse(TEXT("Strict surface requires a transition"), Route().bComplete);
	auto& Transition = Level->Transitions.AddDefaulted_GetRef();
	Transition.Point = Node->NodeId;
	Transition.Surface = Node->Location;
	Transition.bLeaveMesh = false;
	auto Forward = Route();
	TestTrue(TEXT("Cross graph, hybrid and surface"), Forward.bComplete && Forward.bUsedRecast);
	TestEqual(TEXT("One seam"), Forward.Segments.Num(), 2);
	Swap(Q.Start, Q.Goal);
	TestFalse(TEXT("One-way transition"), Route().bComplete);
	Transition.bLeaveMesh = true;
	TestTrue(TEXT("Reopened in reverse"), Route().bComplete);
	FMaxAreaMask Mask;
	const FVector Center = Node->Location + FVector(0, 0, 50);
	Mask.Regions.Add({FBox::BuildAABB(Center, FVector(70)), 4900., 0.f, 0.f, true});
	auto Blocked = [&](FVector A, FVector B, bool Leave){ return Mask.Test(A, B, Leave); };
	TestFalse(TEXT("Hard boundary blocks all providers"), FMaxNavRoutePlanner::FindWithProviders(*World, Q, Graph, Mesh, Blocked).bComplete);
	World->DestroyWorld(false);
	return true;
}
#endif
