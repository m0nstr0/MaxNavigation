#include "MaxNavigationSystem.h"
#include "Modules/ModuleManager.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "AIController.h"
#include "Navigation/PathFollowingComponent.h"
#include "MaxNavQuery.h"
#include "MaxNavObstacles.h"
#if WITH_GAMEPLAY_DEBUGGER
#include "GameplayDebugger.h"
#include "GameplayDebuggerCategory.h"

/** Local debug view for one selected agent. */
class FMaxNavigationCategory final : public FGameplayDebuggerCategory
{
public:
	static TSharedRef<FGameplayDebuggerCategory> Make()
	{
		return MakeShared<FMaxNavigationCategory>();
	}

	virtual void CollectData(APlayerController* OwnerPC, AActor* Actor) override
	{
		const auto* Pawn = Cast<APawn>(Actor);
		if (!Pawn)
		{
			return;
		}
		const auto* Controller = Cast<AAIController>(Pawn->GetController());
		const auto* Follow = Controller ? Controller->GetPathFollowingComponent() : nullptr;
		if (Follow)
		{
			AddTextLine(FString::Printf(TEXT("%s  move %u  segment %d  status %d"), *Pawn->GetName(), uint32(Follow->GetCurrentRequestId()), Follow->GetCurrentPathIndex(), int32(Follow->GetStatus())));
		}
		const auto Policy = FMaxNavRoutePlanner::Resolve(*Pawn->GetWorld(), Pawn->GetNavAgentLocation());
		const auto* Areas = FMaxNavAreas::Get(Pawn->GetWorld());
		AddTextLine(FString::Printf(TEXT("%s / %s  volume %s  revision %u"), *UEnum::GetValueAsString(Policy.Mode), *UEnum::GetValueAsString(Policy.Priority), *GetNameSafe(Policy.Region), Areas ? Areas->Revision() : 0));
		if (Follow && Follow->GetPath().IsValid())
		{
			const auto Path = Follow->GetPath();
			AddTextLine(FString::Printf(TEXT("%s  %.0f cm  %d points"), Path->IsPartial() ? TEXT("partial") : TEXT("full"), Path->GetLength(), Path->GetPathPoints().Num()));
		}
	}
};
#endif

#include "MaxNavDisplay.h"
#include "Debug/DebugDrawService.h"
#include "Engine/Canvas.h"
#include "EngineUtils.h"
#include "SceneView.h"
#include "SceneInterface.h"
#include "MaxNavProjectSettings.h"
#include "Components/BrushComponent.h"
#include "Components/ShapeComponent.h"
#include "Navigation/NavLinkProxy.h"
#include "NavLinkCustomComponent.h"

namespace
{
TAutoConsoleVariable<float> NavFloor(TEXT("max.Nav.Floor"), -10000000.f, TEXT("Floor Z in centimetres, or -10000000 for every floor"));
TAutoConsoleVariable<int32> NavErrors(TEXT("max.Nav.ErrorsOnly"), 0, TEXT("Only show isolated or invalid nodes"));

/** Register on the existing show flag, with no game input binding and no persistent debug lines. */
void DrawNavigation(UCanvas* Canvas, APlayerController* PC)
{
	const auto* View = Canvas ? Canvas->SceneView : nullptr;
	auto* World = View && View->Family && View->Family->Scene ? View->Family->Scene->GetWorld() : nullptr;
	if (!World || !World->IsGameWorld())
	{
		return;
	}
	const FVector Eye = View->ViewLocation;
	auto Project = [&](FVector V, FVector2D& Pixel)
	{
		if (FVector::DotProduct(V - Eye, View->GetViewDirection()) <= 0.)
		{
			return false;
		}
		const auto P = Canvas->Project(V);
		Pixel = FVector2D(P.X, P.Y);
		return true;
	};
	auto Line = [&](FVector A, FVector B, FLinearColor Color, bool Arrow)
	{
		FVector2D S, T;
		if (Project(A, S) && Project(B, T))
		{
			Canvas->K2_DrawLine(S, T, 1.f, Color);
			if (Arrow)
			{
				const auto D = (T - S).GetSafeNormal() * 6.;
				const FVector2D Side(-D.Y * .5, D.X * .5);
				const auto Head = S + (T - S) * .72;
				Canvas->K2_DrawLine(Head, Head - D + Side, 1.5f, Color);
				Canvas->K2_DrawLine(Head, Head - D - Side, 1.5f, Color);
			}
		}
	};
	MaxNavDisplay::Visit(*World, Eye, Line);
}
} // namespace

void MaxNavDisplay::Visit(UWorld& Context, FVector Eye, FLine Line)
{
	auto* World = &Context;
	const auto* WS = UMaxNavigationSourceData::Find(World);
	if (!WS)
	{
		return;
	}
	const auto* Config = GetDefault<UMaxNavProjectSettings>();
	const FVector Lift(0, 0, 12);
	const float Floor = NavFloor.GetValueOnGameThread();
	const auto* Areas = FMaxNavAreas::Get(World);
	auto Box = [&](const FBox& Bounds, FLinearColor Color)
	{
		if (!Bounds.IsValid || (Config->DrawDistance > 0 && Bounds.ComputeSquaredDistanceToPoint(Eye) > FMath::Square(Config->DrawDistance)) ||
		    (Floor > -9999999.f && (Bounds.Max.Z < Floor || Bounds.Min.Z > Floor + 200.)))
		{
			return;
		}
		const auto S = Bounds.GetSize();
		for (int32 Axis = 0; Axis < 3; ++Axis)
		{
			for (int32 Corner = 0; Corner < 4; ++Corner)
			{
				FVector Start = Bounds.Min;
				Start[(Axis + 1) % 3] += S[(Axis + 1) % 3] * (Corner & 1);
				Start[(Axis + 2) % 3] += S[(Axis + 2) % 3] * (Corner >> 1);
				FVector End = Start;
				End[Axis] += S[Axis];
				Line(Start, End, Color, false);
			}
		}
	};
	if (!NavErrors.GetValueOnGameThread())
	{
		for (TActorIterator<AMaxNavigationVolume> It(World); It; ++It)
		{
			Box(It->GetBrushComponent()->Bounds.GetBox(), FLinearColor(.2f, .6f, 1.f));
		}
		if (Areas)
		{
			Areas->ForEachArea([&](const FBox& B, bool bHard)
			                   { Box(B, bHard ? FLinearColor::Red : FLinearColor::Yellow); });
		}
		for (TActorIterator<ANavLinkProxy> It(World); It; ++It)
		{
			auto DrawLink = [&](const FNavigationLink& L, bool Active)
			{
				const FTransform Pose = It->GetActorTransform();
				const FVector A = Pose.TransformPosition(L.Left);
				const FVector B = Pose.TransformPosition(L.Right);
				const auto Color = Active ? FLinearColor(.2f, 1.f, .9f) : FLinearColor::Red;
				if (L.Direction != ENavLinkDirection::RightToLeft)
				{
					Line(A, B, Color, true);
				}
				if (L.Direction != ENavLinkDirection::LeftToRight)
				{
					Line(B, A, Color, true);
				}
			};
			for (const auto& Simple : It->PointLinks)
			{
				DrawLink(Simple, true);
			}
			if (It->bSmartLinkIsRelevant && It->GetSmartLinkComp())
			{
				DrawLink(It->GetSmartLinkComp()->GetLinkModifier(), It->IsSmartLinkEnabled());
			}
		}
	}
	for (const auto& Node : WS->NavigationPoints)
	{
		if (!Node || (Floor > -9999999.f && FMath::Abs(Node->Location.Z - Floor) > 120.) ||
		    (Config->DrawDistance > 0.f && FVector::DistSquared(Eye, Node->Location) > FMath::Square(Config->DrawDistance)))
		{
			continue;
		}
		const FVector A = Node->Location + Lift;
		const bool Error = Node->Links.IsEmpty() || Node->Links.Contains(nullptr) || Node->Links.Contains(Node);
		if (!Error && NavErrors.GetValueOnGameThread())
		{
			continue;
		}
		const auto Color = Error ? FLinearColor::Red : Node->bAIN ? FLinearColor::Green
		                                                          : FLinearColor(0, .65f, 1);
		Line(A - FVector(0, 0, 6), A + FVector(0, 0, 6), Color, false);
		for (const auto& Q : Node->Links)
		{
			if (Q)
			{
				const bool Hard = Areas && Areas->Test(Node->Location, Q->Location, false);
				Line(A, Q->Location + Lift, Hard ? FLinearColor::Red : Q->Links.Contains(Node) ? FLinearColor(0, .5f, .7f)
				                                                                               : FLinearColor::Yellow,
				     true);
			}
		}
	}
	for (const auto& T : WS->Transitions)
	{
		if (const auto* P = WS->NavigationPoints.FindByPredicate([&](const auto& N)
		                                                         { return N && N->NodeId == T.Point; }))
		{
			Line((*P)->Location + Lift, T.Surface + 2 * Lift, FLinearColor(1, .35f, .8f), true);
		}
	}
}

class FMaxNavigationPluginModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override
	{
#if WITH_GAMEPLAY_DEBUGGER
		IGameplayDebugger::Get().RegisterCategory(TEXT("MaxNavigation"), IGameplayDebugger::FOnGetCategory::CreateStatic(&FMaxNavigationCategory::Make));
		IGameplayDebugger::Get().NotifyCategoriesChanged();
#endif
		Hook = FWorldDelegates::OnPreWorldInitialization.AddStatic(&UMaxNavigationSystem::Prepare);
		Drawing = UDebugDrawService::Register(TEXT("Navigation"), FDebugDrawDelegate::CreateStatic(&DrawNavigation));
	}

	virtual void ShutdownModule() override
	{
		FWorldDelegates::OnPreWorldInitialization.Remove(Hook);
		UDebugDrawService::Unregister(Drawing);
#if WITH_GAMEPLAY_DEBUGGER
		if (IGameplayDebugger::IsAvailable())
		{
			IGameplayDebugger::Get().UnregisterCategory(TEXT("MaxNavigation"));
			IGameplayDebugger::Get().NotifyCategoriesChanged();
		}
#endif
	}

private:
	FDelegateHandle Hook;
	FDelegateHandle Drawing;
};
IMPLEMENT_MODULE(FMaxNavigationPluginModule, MaxNavigation)
