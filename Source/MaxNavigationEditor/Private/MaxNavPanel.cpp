#include "MaxNavMode.h"

#include "MaxNavEditorTools.h"
#include "MaxNavProjectSettings.h"
#include "MaxNavLevel.h"
#include "MaxNavQuery.h"
#include "IDetailsView.h"
#include "PropertyCustomizationHelpers.h"
#include "EditorModeManager.h"
#include "Editor.h"
#include "ISettingsModule.h"
#include "PropertyEditorModule.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "MaxNavigationPanel"

TSharedRef<SWidget> FMaxNavMode::Panel()
{
	FDetailsViewArgs Args;
	Args.bUpdatesFromSelection = false;
	Args.bAllowSearch = false;
	Args.bLockable = false;
	Args.bHideSelectionTip = true;
	Args.NameAreaSettings = FDetailsViewArgs::HideNameArea;
	Details = FModuleManager::LoadModuleChecked<FPropertyEditorModule>("PropertyEditor").CreateDetailView(Args);
	Details->OnFinishedChangingProperties().AddRaw(this, &FMaxNavMode::Edited);

	auto Button = [](const FText& Caption, const FText& Hint, TFunction<void()> Run, TFunction<bool()> Enabled = []()
	                                                                                 { return true; })
	{ return SNew(SButton)
		  .HAlign(HAlign_Center)
		  .ContentPadding(FMargin(5, 5))
		  .Text(Caption)
		  .ToolTipText(Hint)
		  .IsEnabled_Lambda([Enabled]()
		                    { return UMaxNavEditorTools::Level() && Enabled(); })
		  .OnClicked_Lambda([Run]()
		                    {
				Run();
				return FReply::Handled(); }); };
	auto Picked = []()
	{ return !UMaxNavEditorTools::Selection().IsEmpty(); };
	auto Pair = []()
	{ return UMaxNavEditorTools::Selection().Num() == 2; };
	auto Link = [](bool bBoth, bool bRemove)
	{
		const auto Points = UMaxNavEditorTools::Selection();
		if (Points.Num() == 2)
		{
			UMaxNavEditorTools::ConnectPoints(Points[0], Points[1], bBoth, bRemove);
		}
	};
	auto Row = [](TSharedRef<SWidget> A, TSharedRef<SWidget> B)
	{
		return SNew(SHorizontalBox) + SHorizontalBox::Slot().FillWidth(1).Padding(2)[A] + SHorizontalBox::Slot().FillWidth(1).Padding(2)[B];
	};
	auto Select = [this](bool bPlacing)
	{
		bAdd = bPlacing;
		if (bAdd)
		{
			UMaxNavEditorTools::SelectPoints({});
		}
		Owner->SetWidgetMode(UE::Widget::WM_Translate);
	};
	const FText RebuildTip = LOCTEXT("Replace", "Replace all affected connections, including manual links. Ctrl+Z undoes the operation.");
	auto BuildTransitions = [this]()
	{
		const FScopedTransaction Undo(LOCTEXT("PortalEdit", "Update surface handoffs"));
		auto* WorldSettings = UMaxNavEditorTools::Level();
		const int32 Count = WorldSettings ? FMaxNavRoutePlanner::BuildTransitions(*WorldSettings) : INDEX_NONE;
		if (Count >= 0)
		{
			Refresh();
		}
		Status = Count < 0 ? LOCTEXT("NoMesh", "Build Recast coverage first.")
		                   : FText::Format(LOCTEXT("PortalCount", "{0} automatic transitions"), Count);
	};
	auto CreateTarget = [this]()
	{
		Status = UMaxNavEditorTools::CreateNamedTarget()
		             ? LOCTEXT("CreatedTarget", "Waypoint created.")
		             : LOCTEXT("TargetError", "Choose an anonymous point with a unique name and a compatible waypoint class.");
	};
	return SNew(SVerticalBox) +
	       SVerticalBox::Slot().AutoHeight()
	           [Row(Button(LOCTEXT("Review", "Check setup"), LOCTEXT("ReviewTip", "Inspect the active system, saved providers and affected level."), [this]()
	                { Status = UMaxNavEditorTools::Review(); }),
	                Button(LOCTEXT("ExportGraph", "Export graph"), LOCTEXT("ExportTip", "Write a text snapshot under Saved/MaxNavigation."), [this]()
	                {
		                const FString Path = UMaxNavEditorTools::ExportGraph();
		                Status = Path.IsEmpty() ? LOCTEXT("NoExport", "No graph or export failed.") : FText::FromString(Path);
	                }))] +
	       SVerticalBox::Slot().AutoHeight()
	           [Button(LOCTEXT("BuildPortals", "Rebuild surface handoffs"),
	                   LOCTEXT("Portals", "Project floor points onto the current Recast mesh and retain manual rules."), BuildTransitions)] +
	       SVerticalBox::Slot().AutoHeight()
	           [Button(LOCTEXT("MakeTarget", "Create named waypoint"),
	                   LOCTEXT("MakeTargetHelp", "Use the project waypoint class. The selected point keeps its address and connections."), CreateTarget)] +
	       SVerticalBox::Slot().AutoHeight().Padding(4)
	           [SNew(SClassPropertyEntryBox)
	                .MetaClass(UMaxNavEditorTools::Level() ? UMaxNavEditorTools::Level()->PointBase() : UMaxNavPointBase::StaticClass())
	                .AllowAbstract(false)
	                .SelectedClass_Lambda([]() -> const UClass*
	                                      { return UMaxNavEditorTools::GetPointClass(); })
	                .OnSetClass_Static(&UMaxNavEditorTools::ChooseClass)] +
	       SVerticalBox::Slot().AutoHeight()
	           [Button(LOCTEXT("ApplyClass", "Change selected point class"), LOCTEXT("ApplyClassTip", "Keep compatible fields and directed edges"), []()
	                   { UMaxNavEditorTools::ChangeClass(); }, []()
	                   { return UMaxNavEditorTools::Selection().Num() == 1; })] +
	       SVerticalBox::Slot().AutoHeight().Padding(6, 6)[SNew(STextBlock).Text_Lambda([this]()
	                                                                                    { return Status; })
	                                                           .AutoWrapText(true)] +
	       SVerticalBox::Slot().AutoHeight()[Row(Button(LOCTEXT("Move", "Select / Move"), LOCTEXT("Pick", "Click a point to move it. Ctrl+click to select another."), [Select]()
	                                                    { Select(false); }),
	                                             Button(LOCTEXT("Add", "Add point"), LOCTEXT("Place", "Click on the floor to add and connect points. Esc returns to Select."), [Select]()
	                                                    { Select(true); }))] +
	       SVerticalBox::Slot().AutoHeight().Padding(6)[SNew(STextBlock).AutoWrapText(true).Text_Lambda([this]()
	                                                                                                    { return bAdd ? LOCTEXT("Adding", "Add  /  Click a floor. Esc to finish.") : LOCTEXT("Selecting", "Move  /  Ctrl+click picks a pair. Shift+click adds a point."); })] +
	       SVerticalBox::Slot().AutoHeight()[Row(Button(LOCTEXT("Delete", "Delete"), LOCTEXT("Remove", "Delete selected navigation points. Named FSM targets are retained."), []()
	                                                    { UMaxNavEditorTools::DeletePoints(); }, []()
	                                                    { return UMaxNavEditorTools::Selection().ContainsByPredicate([](const auto* Node)
		                                                                                                             { return Node->bAIN; }); }),
	                                             Button(LOCTEXT("Check", "Check links"), LOCTEXT("Probe", "Retest all existing links without modifying them."), [this]()
	                                                    { Refresh(); }))] +
	       SVerticalBox::Slot().AutoHeight()[Row(Button(LOCTEXT("One", "A → B"), LOCTEXT("OneTip", "Connect first to second."), [Link]()
	                                                    { Link(false, false); }, Pair),
	                                             Button(LOCTEXT("Both", "A ↔ B"), LOCTEXT("BothTip", "Connect both ways."), [Link]()
	                                                    { Link(true, false); }, Pair))] +
	       SVerticalBox::Slot().AutoHeight()[Row(Button(LOCTEXT("Disconnect", "Unlink pair"), LOCTEXT("UnlinkTip", "Disconnect both ways."), [Link]()
	                                                    { Link(true, true); }, Pair),
	                                             Button(LOCTEXT("Preview", "Preview"), LOCTEXT("PreviewTip", "Preview the selection, or the whole level with no selection, for 8 seconds."), [Picked]()
	                                                    { UMaxNavEditorTools::CalculateLinks(!Picked(), true); }))] +
	       SVerticalBox::Slot().AutoHeight()[Row(Button(LOCTEXT("Selected", "Rebuild selected"), RebuildTip, []()
	                                                    { UMaxNavEditorTools::CalculateLinks(false, false); }, Picked),
	                                             Button(LOCTEXT("All", "Rebuild all"), RebuildTip, []()
	                                                    { UMaxNavEditorTools::CalculateLinks(true, false); }))] +
	       SVerticalBox::Slot().AutoHeight().Padding(6, 3)[SNew(SCheckBox).IsChecked_Lambda([this]()
	                                                                                        { return bFocusLinks ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
	                                                           .OnCheckStateChanged_Lambda([this](ECheckBoxState State)
	                                                                                       {
				bFocusLinks = State == ECheckBoxState::Checked;
				GEditor->RedrawLevelEditingViewports(); })
	                                                           .ToolTipText(LOCTEXT("FocusHint", "With a selection, show only connections to and from its points. Clear selection to see all links."))[SNew(STextBlock).Text(LOCTEXT("Focus", "Focus links on selection"))]] +
	       SVerticalBox::Slot().AutoHeight().Padding(6)[SNew(SCheckBox).IsChecked_Lambda([]()
	                                                                                     { return GetDefault<UMaxNavProjectSettings>()->bRecalculateAfterMove ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
	                                                        .OnCheckStateChanged_Lambda([](ECheckBoxState State)
	                                                                                    {
				auto* Config = GetMutableDefault<UMaxNavProjectSettings>();
				Config->bRecalculateAfterMove = State == ECheckBoxState::Checked;
				Config->TryUpdateDefaultConfigFile(); })[SNew(STextBlock).Text(LOCTEXT("Live", "Rebuild on move release"))]] +
	       SVerticalBox::Slot().AutoHeight().Padding(2)[Button(LOCTEXT("Settings", "Navigation settings"), LOCTEXT("Config", "Project Settings / Plugins / Navigation"), []()
	                                                           { FModuleManager::LoadModuleChecked<ISettingsModule>("Settings").ShowViewer("Project", "Plugins", GetDefault<UMaxNavProjectSettings>()->GetSectionName()); })] +
	       SVerticalBox::Slot().AutoHeight().Padding(6)[SNew(STextBlock).AutoWrapText(true).Text(LOCTEXT("Legend", "Green  ·  Navigation     Blue  ·  FSM\nYellow  ·  One way     Teal  ·  Both ways\nRed  ·  Isolated or invalid"))] + SVerticalBox::Slot().FillHeight(1)[Details.ToSharedRef()];
}

#undef LOCTEXT_NAMESPACE
