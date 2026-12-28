#pragma once

#include "EdMode.h"
#include "EditorUndoClient.h"
#include "MaxNavGraph.h"
#include "ScopedTransaction.h"

class IDetailsView;

/** Level editor mode with a marker hit proxy, a translation widget and an embedded Details view. */
class FMaxNavMode final : public FEdMode, public FEditorUndoClient
{
public:
	static const FEditorModeID Id;

	/** Prepare a graph and install the toolkit for the current editor world. */
	virtual void Enter() override;

	/** Close pending transactions and discard transient editor selection. */
	virtual void Exit() override;

	/** The mode owns a separate panel next to the viewport. */
	virtual bool UsesToolkits() const override
	{
		return true;
	}

	/** Refresh selection and draw diagnostics after a graph operation. */
	void Refresh(bool bGraphChanged = true);

	/** Construct mode controls, legend and the point inspector. */
	TSharedRef<SWidget> Panel();

	/** Select markers and trace floor clicks in Add mode. */
	virtual bool HandleClick(FEditorViewportClient* Client, HHitProxy* Proxy, const FViewportClick& Click) override;

	/** Draw hit-tested proxies and each directed link with its own arrowhead. */
	virtual void Render(const FSceneView* View, FViewport* Viewport, FPrimitiveDrawInterface* PDI) override;

	/** Only translation is meaningful for a floor point. */
	virtual bool UsesTransformWidget() const override
	{
		return true;
	}

	/** Restrict the widget to translation. */
	virtual bool UsesTransformWidget(UE::Widget::EWidgetMode Mode) const override
	{
		return Mode == UE::Widget::WM_Translate;
	}

	/** Hide the widget while placing or when the selection is empty. */
	virtual bool ShouldDrawWidget() const override;

	/** Use the last selected point for the shared pivot. */
	virtual FVector GetWidgetLocation() const override;

	/** Keep unrelated level actors out of the marker selection. */
	virtual bool IsSelectionAllowed(AActor*, bool bSelecting) const override
	{
		return !bSelecting;
	}

	/** Start an edit only on the first non-zero delta. */
	virtual bool InputDelta(FEditorViewportClient* Client, FViewport* Viewport, FVector& Drag, FRotator& Rotation, FVector& Scale) override;

	/** Own the transaction for marker drags. The viewport must not start a second actor transaction. */
	virtual bool StartTracking(FEditorViewportClient* Client, FViewport* Viewport) override;

	/** Claim transforms routed through the new gizmo interface. */
	virtual bool BeginTransform(const FGizmoState& State) override;

	/** Finish the legacy widget transaction on release. */
	virtual bool EndTracking(FEditorViewportClient* Client, FViewport* Viewport) override;

	/** Finish the gizmo transaction on release. */
	virtual bool EndTransform(const FGizmoState& State) override;

	/** Handle Delete and Escape within this mode. */
	virtual bool InputKey(FEditorViewportClient* Client, FViewport* Viewport, FKey Key, EInputEvent Event) override;

	/** Route the editor Delete command to the graph. */
	virtual EEditAction::Type GetActionEditDelete() override
	{
		return EEditAction::Process;
	}

	/** Remove only selected non-FSM nodes. */
	virtual bool ProcessEditDelete() override;

	/** Refresh the inspector and validation after Undo. */
	virtual void PostUndo(bool bSuccess) override
	{
		Refresh();
	}

	/** Refresh the inspector and validation after Redo. */
	virtual void PostRedo(bool bSuccess) override
	{
		Refresh();
	}

private:
	int32 EdgeCount = 0;
	/** Complete both legacy and new UE gizmo transactions through a single release path. */
	bool FinishMove();

	/** Commit an edit from the point details pane. */
	void Edited(const FPropertyChangedEvent& Event);

	/** Update parameters after a change in project settings. */
	void ConfigChanged(UObject* Object, FPropertyChangedEvent& Event);

	TSharedPtr<IDetailsView> Details;

	TSet<MaxNavEditing::FEdge> Invalid;

	TSet<UMaxNavPointBase*> Broken;

	TUniquePtr<FScopedTransaction> DragTransaction;

	bool bAdd = false;

	bool bFocusLinks = true;

	bool bMarkerTracking = false;

	bool bMarkerTransform = false;

	FText Status;
};
