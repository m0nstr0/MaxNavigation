#include "MaxNavQuery.h"
#include "ActorFactories/ActorFactory.h"
#include "Builders/CubeBuilder.h"
#include "Engine/World.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS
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
	TestTrue(TEXT("Nested rule"), FMaxNavPolicy::Resolve(*World, Node->Location).Region == Seam);
	Surface->VolumePriority = 1;
	TestTrue(TEXT("Priority before nesting"), FMaxNavPolicy::Resolve(*World, Node->Location).Region == Surface);
	Surface->VolumePriority = 0;
	// Only the common region admits both providers. The level default covers the left end.
	Surface->SetActorLocation(FVector(850., 0., 0.));
	Seam->VolumePriority = 1;
	TestEqual(TEXT("Hybrid seam"), FMaxNavPolicy::Resolve(*World, Node->Location).Mode, EMaxRouteMode::Hybrid);
	World->DestroyWorld(false);
	return true;
}
#endif
