#include "MaxNavPreviewComponent.h"

#include "DebugRenderSceneProxy.h"
#include "Editor.h"
#include "LevelEditorViewport.h"
#include "MaxNavDisplay.h"
#include "MaxNavLevel.h"
#include "SceneView.h"

namespace
{
TWeakObjectPtr<UMaxNavPreviewComponent> Preview;

/** Respect P separately for each view, including ortho and high resolution captures. */
class FMaxNavPreviewProxy final : public FDebugRenderSceneProxy
{
public:
	explicit FMaxNavPreviewProxy(const UMaxNavPreviewComponent* Owner) : FDebugRenderSceneProxy(Owner)
	{
		MaxNavDisplay::Visit(*Owner->GetWorld(), Owner->Eye, [this](FVector A, FVector B, FLinearColor Colour, bool bArrow)
		{
			const FColor Ink = Colour.ToFColor(true);
			Lines.Emplace(A, B, Ink, 1.f, SDPG_Foreground);
			if (bArrow)
			{
				const auto Direction = (B - A).GetSafeNormal();
				const auto Side = FVector::CrossProduct(FVector::UpVector, Direction).GetSafeNormal();
				const auto Head = FMath::Lerp(A, B, .72);
				for (const double Sign : {-1., 1.})
				{
					Lines.Emplace(Head, Head - Direction * 7. + Side * (Sign * 3.), Ink, 1.f, SDPG_Foreground);
				}
			}
		});
	}

	virtual FPrimitiveViewRelevance GetViewRelevance(const FSceneView* View) const override
	{
		FPrimitiveViewRelevance Result;
		Result.bDrawRelevance = View->Family->EngineShowFlags.Navigation;
		Result.bDynamicRelevance = true;
		Result.bEditorPrimitiveRelevance = UseEditorCompositing(View);
		return Result;
	}
};
}

FBoxSphereBounds UMaxNavPreviewComponent::CalcBounds(const FTransform&) const
{
	return FBoxSphereBounds(FVector::ZeroVector, FVector(HALF_WORLD_MAX), HALF_WORLD_MAX);
}

FPrimitiveSceneProxy* UMaxNavPreviewComponent::CreateSceneProxy()
{
	return new FMaxNavPreviewProxy(this);
}

void UMaxNavPreviewComponent::RemovePreview()
{
	if (auto* Component = Preview.Get())
	{
		Component->DestroyComponent();
	}
	Preview.Reset();
}

bool UMaxNavPreviewComponent::UpdatePreview(float)
{
	if (!GEditor || IsGarbageCollecting() || IsEngineExitRequested())
	{
		return true;
	}
	auto* World = GEditor->GetEditorWorldContext().World();
	auto* Owner = UMaxNavigationSourceData::Find(World) ? World->GetWorldSettings() : nullptr;
	FLevelEditorViewportClient* Active = nullptr;
	for (auto* Client : GEditor->GetLevelViewportClients())
	{
		if (Owner && Client && Client->GetWorld() == World && Client->EngineShowFlags.Navigation)
		{
			Active = Client;
			if (Client == GCurrentLevelEditingViewportClient)
			{
				break;
			}
		}
	}
	if (!Active || (Preview.IsValid() && Preview->GetOwner() != Owner))
	{
		RemovePreview();
	}
	if (Active)
	{
		if (!Preview.IsValid())
		{
			Preview = NewObject<UMaxNavPreviewComponent>(Owner, NAME_None, RF_Transient | RF_DuplicateTransient | RF_TextExportTransient);
			Preview->SetCanEverAffectNavigation(false);
			Preview->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			Preview->SetHiddenInGame(true);
			Preview->SetIsVisualizationComponent(true);
			Preview->Eye = Active->GetViewLocation();
			Preview->RegisterComponentWithWorld(World);
		}
		else
		{
			Preview->Eye = Active->GetViewLocation();
			Preview->MarkRenderStateDirty();
		}
		Active->Invalidate(false, false);
	}
	return true;
}
