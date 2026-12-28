#include "MaxNavMode.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "MaxNavEditorTools.h"
#include "MaxNavProjectSettings.h"
#include "Editor.h"
#include "EditorModeManager.h"
#include "LevelEditorViewport.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "MaxNavLevel.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMaxNavigationDragTest, "Max.Navigation.ModeDrag", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FMaxNavigationDragTest::RunTest(const FString&)
{
	auto* Client = GCurrentLevelEditingViewportClient;
	auto* Level = UMaxNavEditorTools::Level();
	if (!Client || !Level || Level->NavigationPoints.IsEmpty() || !FParse::Param(FCommandLine::Get(), TEXT("MaxNavEditFixture")))
	{
		if (FParse::Param(FCommandLine::Get(), TEXT("MaxNavEditFixture")))
		{
			AddError(TEXT("The requested fixture has no editing viewport or graph"));
			return false;
		}
		AddInfo(TEXT("Requires a disposable editor session with -MaxNavEditFixture and an imported level open."));
		return true;
	}
	auto* ModeTools = &GLevelEditorModeTools();
	UMaxNavEditorTools::OpenMode();
	auto* Mode = ModeTools->GetActiveModeTyped<FMaxNavMode>(FMaxNavMode::Id);
	const auto* Found = Level->NavigationPoints.FindByPredicate([](auto& P)
	                                                            { return P->bAIN && P->Links.Num() > 0; });
	if (!TestNotNull(TEXT("Registered mode"), Mode) || !TestNotNull(TEXT("Connected point"), Found))
	{
		UMaxNavEditorTools::CloseMode();
		return false;
	}
	UMaxNavPointBase* Point = Found->Get();
	UMaxNavEditorTools::SelectPoints({Point});
	const auto Links = Point->Links;
	const FVector Before = Point->Location;
	const auto Axis = Client->GetCurrentWidgetAxis();
	Client->SetCurrentWidgetAxis(EAxisList::Z);
	TestTrue(TEXT("Translation widget visible"), Mode->ShouldDrawWidget());
	TestTrue(TEXT("Claim marker transaction"), Mode->StartTracking(Client, Client->Viewport));
	for (int32 Index = 0; Index < 2; ++Index)
	{
		FVector Drag(0, 0, 6000);
		FRotator Rotation = FRotator::ZeroRotator;
		FVector Scale = FVector::ZeroVector;
		TestTrue(TEXT("Marker delta"), Mode->InputDelta(Client, Client->Viewport, Drag, Rotation, Scale));
		TestTrue(TEXT("No rebuild before release"), Point->Links == Links);
	}
	TestTrue(TEXT("Commit marker transaction"), Mode->EndTracking(Client, Client->Viewport));
	Client->SetCurrentWidgetAxis(Axis);
	TestEqual(TEXT("Both deltas applied"), Point->Location, Before + FVector(0, 0, 12000));
	if (GetDefault<UMaxNavProjectSettings>()->bRecalculateAfterMove)
	{
		TestTrue(TEXT("Remove connections on release"), Point->Links.IsEmpty());
	}
	if (Point->Location != Before)
	{
		TestTrue(TEXT("Undo drag"), GEditor->UndoTransaction());
		TestEqual(TEXT("Undo both deltas together"), Point->Location, Before);
		TestTrue(TEXT("Restore all original links"), Point->Links == Links);
		TestTrue(TEXT("Redo the entire drag"), GEditor->RedoTransaction());
		TestEqual(TEXT("Redo two offsets"), Point->Location, Before + FVector(0, 0, 12000));
		TestTrue(TEXT("Restore fixture"), GEditor->UndoTransaction());
	}
	UMaxNavEditorTools::CloseMode();
	return true;
}
#endif
