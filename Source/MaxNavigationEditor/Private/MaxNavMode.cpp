#include "MaxNavMode.h"
#include "MaxNavigationData.h"
#include "EngineUtils.h"

#include "MaxNavEditorTools.h"
#include "MaxNavProjectSettings.h"
#include "MaxNavLevel.h"
#include "Editor.h"
#include "EditorModeManager.h"
#include "EditorViewportClient.h"
#include "Engine/World.h"
#include "HitProxies.h"
#include "IDetailsView.h"
#include "PrimitiveDrawingUtils.h"
#include "SceneManagement.h"
#include "SceneView.h"
#include "Toolkits/BaseToolkit.h"
#include "Toolkits/ToolkitManager.h"

#define LOCTEXT_NAMESPACE "MaxNavigationMode"

const FEditorModeID FMaxNavMode::Id = TEXT("EM_MaxNavigation");

/** A weak handle prevents a pending viewport hit from keeping a deleted point alive. */
struct HMaxNavMarker final : public HHitProxy
{
	DECLARE_HIT_PROXY();

	TWeakObjectPtr<UMaxNavPointBase> Point;

	explicit HMaxNavMarker(UMaxNavPointBase* InPoint) : HHitProxy(HPP_World), Point(InPoint)
	{
	}

	virtual EMouseCursor::Type GetMouseCursor() override
	{
		return EMouseCursor::Crosshairs;
	}
};

IMPLEMENT_HIT_PROXY(HMaxNavMarker, HHitProxy);

namespace
{
/** Toolkit hosted by the editor's standard Modes tab. */
class FMaxNavToolkit final : public FModeToolkit
{
public:
	TSharedPtr<SWidget> Content;

	virtual FName GetToolkitFName() const override
	{
		return TEXT("MaxNavigation");
	}

	virtual FText GetBaseToolkitName() const override
	{
		return LOCTEXT("Name", "Max Navigation");
	}

	virtual FEdMode* GetEditorMode() const override
	{
		return GLevelEditorModeTools().GetActiveMode(FMaxNavMode::Id);
	}

	virtual TSharedPtr<SWidget> GetInlineContent() const override
	{
		return Content;
	}
};
} // namespace

void FMaxNavMode::Enter()
{
	FEdMode::Enter();
	bAdd = false;
	GEditor->SelectNone(true, true);
	if (auto* Settings = UMaxNavEditorTools::Level())
	{

		for (UMaxNavPointBase* Point : Settings->NavigationPoints)
		{
			Point->SetFlags(RF_Transactional);
		}
		MaxNavEditing::SyncTargets(*Settings);
	}
	Owner->SetWidgetMode(UE::Widget::WM_Translate);
	GEditor->RegisterForUndo(this);
	FCoreUObjectDelegates::OnObjectPropertyChanged.AddRaw(this, &FMaxNavMode::ConfigChanged);
	auto PanelToolkit = MakeShared<FMaxNavToolkit>();
	Toolkit = PanelToolkit;
	PanelToolkit->Content = Panel();
	Toolkit->Init(Owner->GetToolkitHost());
	Refresh();
}

void FMaxNavMode::Exit()
{
	FinishMove();
	bMarkerTransform = false;
	bMarkerTracking = false;
	FCoreUObjectDelegates::OnObjectPropertyChanged.RemoveAll(this);
	GEditor->UnregisterForUndo(this);
	if (Details)
	{
		Details->OnFinishedChangingProperties().RemoveAll(this);
		Details->SetObject(nullptr);
		Details.Reset();
	}
	if (Toolkit)
	{
		FToolkitManager::Get().CloseToolkit(Toolkit.ToSharedRef());
		Toolkit.Reset();
	}
	Invalid.Reset();
	Broken.Reset();
	FEdMode::Exit();
}

void FMaxNavMode::Refresh(bool bGraphChanged)
{
	const auto Selected = UMaxNavEditorTools::Selection();
	Status = LOCTEXT("EmptyLevel", "Shift-click a floor to create the first point.");
	if (auto* Settings = UMaxNavEditorTools::Level())
	{
		// Selection changes only affect highlighting and Details. Reuse the last clearance inspection.
		if (bGraphChanged)
		{
			Broken.Reset();
			Invalid.Reset();
			for (TActorIterator<AMaxNavigationData> It(Settings->GetWorld()); It; ++It)
			{
				It->RefreshGraph(true);
			}
			MaxNavEditing::Inspect(*Settings, Invalid);
			for (const auto& Edge : Invalid)
			{
				Broken.Add(Edge.Key);
			}
			EdgeCount = 0;
			TMap<FName, UMaxNavPointBase*> Names;
			for (UMaxNavPointBase* Point : Settings->NavigationPoints)
			{
				if (Point->Links.IsEmpty() || Point->Address.IsNone())
				{
					Broken.Add(Point);
				}
				if (auto* Other = Names.FindRef(Point->Address))
				{
					Broken.Add(Other);
					Broken.Add(Point);
				}
				Names.Add(Point->Address, Point);
				EdgeCount += Point->Links.Num();
			}
		}
		Status = FText::Format(LOCTEXT("Stats", "{0} points    {1} links    {2} to check\n{3} selected    {4} outgoing"), Settings->NavigationPoints.Num(),
		                       EdgeCount, Broken.Num(), Selected.Num(), Selected.IsEmpty() ? 0 : Selected.Last()->Links.Num());
	}
	if (Details)
	{
		Details->SetObject(Selected.IsEmpty() ? static_cast<UObject*>(UMaxNavEditorTools::Level()) : Selected.Last(), true);
	}
	GEditor->RedrawLevelEditingViewports();
}

void FMaxNavMode::ConfigChanged(UObject* Object, FPropertyChangedEvent& Event)
{
	if (Object == GetDefault<UMaxNavProjectSettings>() && !(Event.ChangeType & EPropertyChangeType::Interactive))
	{
		Refresh();
	}
}

void FMaxNavMode::Edited(const FPropertyChangedEvent& Event)
{
	const auto Selection = UMaxNavEditorTools::Selection();
	auto* Settings = UMaxNavEditorTools::Level();
	if (!Settings || Event.ChangeType & EPropertyChangeType::Interactive)
	{
		return;
	}
	if (Selection.IsEmpty())
	{
		// The level already published mode and priority changes in PostEditChangeProperty.
		const FName Member = Event.GetMemberPropertyName();
		Refresh(Member != GET_MEMBER_NAME_CHECKED(UMaxNavigationSourceData, NavigationMode) &&
			Member != GET_MEMBER_NAME_CHECKED(UMaxNavigationSourceData, HybridPriority));
		return;
	}
	auto* Point = Selection.Last();
	if (Event.GetMemberPropertyName() == GET_MEMBER_NAME_CHECKED(UMaxNavPointBase, Location))
	{
		MaxNavEditing::Moved(*Settings, {Point});
	}
	else
	{
		if (auto* Target = Point->Target.Get(); IsValid(Target))
		{
			Target->Modify();
			Target->Address = Point->Address;
			Point->SynchronizeTarget(false);
			Target->SetActorRotation(Point->Rotation);
		}
		if (Event.GetMemberPropertyName() != GET_MEMBER_NAME_CHECKED(UMaxNavPointBase, Rotation))
		{

			MaxNavEditing::UpdateAnchors(*Settings);
			if (GetDefault<UMaxNavProjectSettings>()->bRecalculateAfterMove)
			{
				MaxNavEditing::Rebuild(*Settings, {Point}, false, false);
			}
		}
	}
	Refresh();
}

bool FMaxNavMode::HandleClick(FEditorViewportClient* Client, HHitProxy* Proxy, const FViewportClick& Click)
{
	auto* Settings = UMaxNavEditorTools::Level();
	if (!Client || !Client->GetWorld() || Click.GetKey() != EKeys::LeftMouseButton || Click.IsAltDown())
	{
		return false;
	}
	if (Settings && Proxy && Proxy->IsA(HMaxNavMarker::StaticGetType()))
	{
		auto* Point = static_cast<HMaxNavMarker*>(Proxy)->Point.Get();
		if (Point && Settings->NavigationPoints.Contains(Point))
		{
			auto Picked = Click.IsControlDown() ? UMaxNavEditorTools::Selection() : TArray<UMaxNavPointBase*>();
			if (!Picked.Remove(Point))
			{
				Picked.Add(Point);
			}
			bAdd = false;
			UMaxNavEditorTools::SelectPoints(Picked);
		}
		return true;
	}
	if (bAdd || Click.IsShiftDown())
	{
		FHitResult Hit;
		const FVector Start = Click.GetOrigin();
		if (Client->GetWorld()->LineTraceSingleByObjectType(Hit, Start, Start + Click.GetDirection() * HALF_WORLD_MAX,
		                                                      FCollisionObjectQueryParams(ECC_WorldStatic), FCollisionQueryParams(SCENE_QUERY_STAT(MaxNavigationPlacement), false)) &&
		    !Hit.bStartPenetrating && Hit.ImpactNormal.Z >= GetDefault<UMaxNavProjectSettings>()->FloorNormalZ)
		{
			UMaxNavEditorTools::AddPoint(Hit.ImpactPoint);
		}
		return true;
	}
	UMaxNavEditorTools::SelectPoints({});
	return true;
}

bool FMaxNavMode::ShouldDrawWidget() const
{
	return !bAdd && !UMaxNavEditorTools::Selection().IsEmpty();
}

FVector FMaxNavMode::GetWidgetLocation() const
{
	const auto Points = UMaxNavEditorTools::Selection();
	return Points.IsEmpty() ? FVector::ZeroVector : Points.Last()->Location;
}

bool FMaxNavMode::InputDelta(FEditorViewportClient* Client, FViewport*, FVector& Drag, FRotator&, FVector&)
{
	if (!ShouldDrawWidget() || Client->GetCurrentWidgetAxis() == EAxisList::None || Drag.IsNearlyZero())
	{
		return false;
	}
	const auto Selection = UMaxNavEditorTools::Selection();
	if (!DragTransaction)
	{
		DragTransaction = MakeUnique<FScopedTransaction>(LOCTEXT("Drag", "Move navigation points"), !GEditor->IsTransactionActive());
		for (auto* Point : Selection)
		{
			Point->Modify();
		}
	}
	for (auto* Point : Selection)
	{
		Point->Location += Drag;
		if (auto* Target = Point->Target.Get(); IsValid(Target))
		{
			Target->Modify();
			Target->SetActorLocation(Point->Location);
		}
	}
	return true;
}

bool FMaxNavMode::FinishMove()
{
	if (!DragTransaction)
	{
		return false;
	}
	if (auto* Settings = UMaxNavEditorTools::Level())
	{
		MaxNavEditing::Moved(*Settings, UMaxNavEditorTools::Selection());
	}
	DragTransaction.Reset();
	Refresh();
	return true;
}

bool FMaxNavMode::StartTracking(FEditorViewportClient* Client, FViewport* Viewport)
{
	bMarkerTracking = ShouldDrawWidget() && Client->GetCurrentWidgetAxis() != EAxisList::None;
	return bMarkerTracking || FEdMode::StartTracking(Client, Viewport);
}

bool FMaxNavMode::BeginTransform(const FGizmoState& State)
{
	bMarkerTransform = ShouldDrawWidget();
	return bMarkerTransform || FEdMode::BeginTransform(State);
}

bool FMaxNavMode::EndTracking(FEditorViewportClient* Client, FViewport* Viewport)
{
	FinishMove();
	const bool bHandled = bMarkerTracking;
	bMarkerTracking = false;
	return bHandled || FEdMode::EndTracking(Client, Viewport);
}

bool FMaxNavMode::EndTransform(const FGizmoState& State)
{
	FinishMove();
	const bool bHandled = bMarkerTransform;
	bMarkerTransform = false;
	return bHandled || FEdMode::EndTransform(State);
}

bool FMaxNavMode::InputKey(FEditorViewportClient* Client, FViewport* Viewport, FKey Key, EInputEvent Event)
{
	if (Event == IE_Pressed && Key == EKeys::Delete)
	{
		return ProcessEditDelete();
	}
	if (Event == IE_Pressed && Key == EKeys::Escape && !DragTransaction)
	{
		bAdd = false;
		UMaxNavEditorTools::SelectPoints({});
		return true;
	}
	return FEdMode::InputKey(Client, Viewport, Key, Event);
}

bool FMaxNavMode::ProcessEditDelete()
{
	if (!DragTransaction)
	{
		UMaxNavEditorTools::DeletePoints();
	}
	return true;
}

void FMaxNavMode::Render(const FSceneView* View, FViewport* Viewport, FPrimitiveDrawInterface* PDI)
{
	FEdMode::Render(View, Viewport, PDI);
	const auto* Settings = UMaxNavEditorTools::Level();
	if (!Settings || View->bIsGameView)
	{
		return;
	}
	const auto* Config = GetDefault<UMaxNavProjectSettings>();
	const auto Selected = UMaxNavEditorTools::Selection();
	const bool bFocus = bFocusLinks && !Selected.IsEmpty();
	const float Radius = Config->MarkerRadius;
	const FVector Lift(0, 0, Radius + 4.f);
	for (UMaxNavPointBase* Point : Settings->NavigationPoints)
	{
		const FVector A = Point->Location + Lift;
		const bool bSelected = Selected.Contains(Point);
		if (!bSelected && View->IsPerspectiveProjection() && Config->DrawDistance > 0 &&
		    FVector::DistSquared(A, View->ViewLocation) > FMath::Square(Config->DrawDistance) &&
		    !(bFocus && Point->Links.ContainsByPredicate([&](const auto& Link)
		                                                 { return Selected.Contains(Link.Get()); })))
		{
			continue;
		}
		const FLinearColor Color = Broken.Contains(Point) ? FLinearColor::Red : Point->bAIN ? FLinearColor(.06f, .88f, .45f)
		                                                                                    : FLinearColor(.07f, .56f, 1.f);
		if (!PDI->IsHitTesting())
		{
			for (UMaxNavPointBase* To : Point->Links)
			{
				if (!IsValid(To) || To == Point || (bFocus && !bSelected && !Selected.Contains(To)))
				{
					continue;
				}
				const FVector B = To->Location + Lift;
				const bool bBoth = To->Links.Contains(Point);
				const bool bError = Invalid.Contains({Point, To});
				const FVector Forward = (B - A).GetSafeNormal();
				const FVector Side = FVector::CrossProduct(Forward, View->GetViewDirection()).GetSafeNormal();
				const FVector Offset = bBoth ? Side * 2.5 : FVector::ZeroVector;
				const FVector Tip = FMath::Lerp(A, B, .65) + Offset;
				const double Arrow = FMath::Min(14., FVector::Distance(A, B) * .2);
				const FLinearColor Edge = bError ? FLinearColor::Red : bSelected ? FLinearColor::White
				                                                   : bBoth       ? FLinearColor(.02f, .55f, .57f)
				                                                                 : FLinearColor(1.f, .62f, .05f);
				PDI->DrawLine(A + Offset, B + Offset, Edge, SDPG_World, bSelected ? 2.f : 1.f, 0, true);
				for (const double Sign : {-1., 1.})
				{
					PDI->DrawLine(Tip, Tip - Forward * Arrow + Side * (Sign * Arrow * .45), Edge, SDPG_World, 2.f, 0, true);
				}
			}
		}
		PDI->SetHitProxy(new HMaxNavMarker(Point));
		PDI->DrawLine(A, Point->Location, Color, SDPG_World, 2.f, 0, true);
		PDI->DrawPoint(A, Color, 11.f, SDPG_World);
		DrawWireSphere(PDI, A, Color, Radius, 10, SDPG_World, 1.f, 0, true);
		if (bSelected)
		{
			DrawWireSphere(PDI, A, FLinearColor::White, Radius + 3.f, 12, SDPG_World, 1.f, 0, true);
		}
		PDI->SetHitProxy(nullptr);
	}
}

#undef LOCTEXT_NAMESPACE
