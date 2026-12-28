#include "MaxNavEditorTools.h"

#include "MaxNavMode.h"
#include "MaxNavProjectSettings.h"
#include "MaxNavLevel.h"
#include "Misc/MessageDialog.h"
#include "ActorFactories/ActorFactory.h"

#include "Builders/CubeBuilder.h"
#include "Editor.h"
#include "EditorModeManager.h"
#include "EditorModeRegistry.h"
#include "EngineUtils.h"
#include "NavMesh/NavMeshBoundsVolume.h"
#include "NavMesh/RecastNavMesh.h"
#include "NavigationSystem.h"
#include "ToolMenus.h"

#define LOCTEXT_NAMESPACE "MaxNavigationEditor"

namespace
{
TArray<TWeakObjectPtr<UMaxNavPointBase>> Picks;
TWeakObjectPtr<UClass> ChosenClass;

/** Propagate changes to the active mode only. */
void RefreshMode()
{
	if (auto* Mode = GLevelEditorModeTools().GetActiveModeTyped<FMaxNavMode>(FMaxNavMode::Id))
	{
		Mode->Refresh();
	}
	GEditor->RedrawLevelEditingViewports();
}
} // namespace

void UMaxNavEditorTools::Startup()
{
	if (!IsRunningCommandlet())
	{
		FEditorModeRegistry::Get().RegisterMode<FMaxNavMode>(FMaxNavMode::Id, LOCTEXT("Name", "Max Navigation"),
		                                                     FSlateIcon(FAppStyle::GetAppStyleSetName(), "ClassIcon.NavMeshBoundsVolume"), true, 560);
	}
}

void UMaxNavEditorTools::Shutdown()
{
	Picks.Reset();
	if (!IsRunningCommandlet())
	{
		FEditorModeRegistry::Get().UnregisterMode(FMaxNavMode::Id);
	}
}

void UMaxNavEditorTools::RegisterMenus()
{
	UToolMenus::Get()->ExtendMenu("LevelEditor.MainMenu.Tools")->FindOrAddSection("MaxNavigation").AddMenuEntry("MaxNavigation", LOCTEXT("Name", "Max Navigation"), LOCTEXT("Hint", "Edit the level navigation graph"), FSlateIcon(FAppStyle::GetAppStyleSetName(), "ClassIcon.NavMeshBoundsVolume"), FUIAction(FExecuteAction::CreateStatic(&UMaxNavEditorTools::OpenMode), FCanExecuteAction::CreateLambda([]()
	                                                                                                                                                                                                                                                                                                                                                                                                         { return Level() != nullptr; })));
}

AMaxNavWorldSettings* UMaxNavEditorTools::Level()
{
	auto* World = GEditor && !GEditor->PlayWorld ? GEditor->GetEditorWorldContext().World() : nullptr;
	return World && World->GetCurrentLevel() == World->PersistentLevel ? Cast<AMaxNavWorldSettings>(World->GetWorldSettings()) : nullptr;
}

void UMaxNavEditorTools::OpenMode()
{
	if (Level())
	{
		GLevelEditorModeTools().ActivateMode(FMaxNavMode::Id);
	}
}

void UMaxNavEditorTools::CloseMode()
{
	GLevelEditorModeTools().DeactivateMode(FMaxNavMode::Id);
	Picks.Reset();
}

TArray<UMaxNavPointBase*> UMaxNavEditorTools::GetPoints()
{
	TArray<UMaxNavPointBase*> Result;
	if (const auto* Settings = Level())
	{
		Result.Append(Settings->NavigationPoints);
	}
	return Result;
}

TArray<UMaxNavPointBase*> UMaxNavEditorTools::Selection()
{
	TArray<UMaxNavPointBase*> Result;
	if (auto* Settings = Level())
	{
		for (const auto& Ref : Picks)
		{
			if (Ref.IsValid() && Settings->NavigationPoints.Contains(Ref.Get()))
			{
				Result.Add(Ref.Get());
			}
		}
	}
	return Result;
}

void UMaxNavEditorTools::SelectPoints(const TArray<UMaxNavPointBase*>& Points)
{
	Picks.Reset();
	for (auto* Point : Points)
	{
		Picks.AddUnique(Point);
	}
	RefreshMode();
}

UMaxNavPointBase* UMaxNavEditorTools::AddPoint(FVector Location)
{
	auto* Settings = Level();
	if (!Settings || Location.ContainsNaN())
	{
		return nullptr;
	}
	const FScopedTransaction Undo(LOCTEXT("Create", "Add navigation point"));

	TSet<FName> Names;
	const double Min = FMath::Square(GetDefault<UMaxNavProjectSettings>()->MinPointDistance);
	for (const UMaxNavPointBase* Existing : Settings->NavigationPoints)
	{
		if (FVector::DistSquared(Existing->Location, Location) < Min)
		{
			return nullptr;
		}
		Names.Add(Existing->Address);
	}
	Settings->Modify();
	auto* Point = NewObject<UMaxNavPointBase>(Settings, Settings->ResolvePointClass(ChosenClass.Get()), NAME_None, RF_Transactional);
	Point->Location = Location;
	Point->RefreshRegion(*Settings->GetWorld());
	Point->NodeId = FGuid::NewGuid();
	FString Prefix = Point->RegionName();
	Prefix.RemoveFromStart(TEXT("::"));
	Prefix.RemoveFromEnd(TEXT("::"));
	int32 I = 0;
	do
	{
		Point->Address = *FString::Printf(TEXT("::%s::AIN_User_%04d"), *Prefix, ++I);
	} while (Names.Contains(Point->Address));

	Settings->NavigationPoints.Add(Point);
	MaxNavEditing::UpdateAnchors(*Settings);
	MaxNavEditing::Rebuild(*Settings, {Point}, false, false);
	SelectPoints({Point});
	return Point;
}

bool UMaxNavEditorTools::MovePoint(UMaxNavPointBase* Point, FVector Location)
{
	auto* Settings = Level();
	if (!Settings || !IsValid(Point) || !Settings->NavigationPoints.Contains(Point) || Location.ContainsNaN())
	{
		return false;
	}
	const FScopedTransaction Undo(LOCTEXT("Move", "Move navigation point"));
	Point->Modify();
	Point->Location = Location;
	MaxNavEditing::Moved(*Settings, {Point});
	RefreshMode();
	return true;
}

bool UMaxNavEditorTools::ConnectPoints(UMaxNavPointBase* From, UMaxNavPointBase* To, bool bBothWays, bool bRemove)
{
	auto* Settings = Level();
	if (!Settings || !IsValid(From) || !IsValid(To) || From == To || !Settings->NavigationPoints.Contains(From) || !Settings->NavigationPoints.Contains(To))
	{
		return false;
	}
	const FScopedTransaction Undo(LOCTEXT("Manual", "Edit navigation links"));
	auto Apply = [bRemove](UMaxNavPointBase* A, UMaxNavPointBase* B)
	{
		A->Modify();
		if (bRemove)
		{
			A->Links.Remove(B);
		}
		else
		{
			A->Links.AddUnique(B);
		}
	};
	Apply(From, To);
	if (bBothWays)
	{
		Apply(To, From);
	}
	RefreshMode();
	return true;
}

int32 UMaxNavEditorTools::CalculateLinks(bool bAllPoints, bool bPreview)
{
	auto* Settings = Level();
	if (!Settings)
	{
		return -1;
	}
	const FScopedTransaction Undo(LOCTEXT("Recalculate", "Recalculate navigation links"), !bPreview);
	const int32 Count = MaxNavEditing::Rebuild(*Settings, Selection(), bAllPoints, bPreview);
	RefreshMode();
	return Count;
}

int32 UMaxNavEditorTools::DeletePoints()
{
	auto* Settings = Level();
	auto Points = Selection();
	Points.RemoveAll([](auto* Point)
	                 { return !Point->bAIN; });
	if (!Settings || Points.IsEmpty())
	{
		return 0;
	}
	const FScopedTransaction Undo(LOCTEXT("Delete", "Delete navigation points"));
	Settings->Modify();
	for (UMaxNavPointBase* Point : Points)
	{
		Settings->NavigationPoints.Remove(Point);
		Settings->Transitions.RemoveAll([Point](const auto& T)
		                                { return T.Point == Point->NodeId; });
	}
	for (UMaxNavPointBase* Node : Settings->NavigationPoints)
	{
		auto Removed = [&](const auto& Ref)
		{ return Points.Contains(Ref.Get()); };
		if (Node->Links.ContainsByPredicate(Removed))
		{
			Node->Modify();
			Node->Links.RemoveAll(Removed);
		}
	}
	MaxNavEditing::UpdateAnchors(*Settings);
	SelectPoints({});
	return Points.Num();
}

bool UMaxNavEditorTools::AddComparisonBounds()
{
	using namespace MaxNavEditing;
	auto* N = Level();
	auto* W = N ? N->GetWorld() : nullptr;
	auto* Nav = W ? FNavigationSystem::GetCurrent<UNavigationSystemV1>(W) : nullptr;
	if (!N || !Nav || Nav->IsNavigationBuildingLocked() || TActorIterator<ANavMeshBoundsVolume>(W))
	{
		return false;
	}
	FBox Box(ForceInit);
	for (FPoint* P : N->NavigationPoints)
	{
		if (IsValid(P))
		{
			Box += P->Location;
		}
	}
	if (!Box.IsValid)
	{
		return false;
	}
	FActorSpawnParameters Args;
	Args.ObjectFlags = RF_Transient;
	auto* V = W->SpawnActor<ANavMeshBoundsVolume>(ANavMeshBoundsVolume::StaticClass(), FTransform::Identity, Args);
	if (!V)
	{
		return false;
	}
	const FVector Size = Box.GetSize() + FVector(400, 400, 500);
	auto* Builder = NewObject<UCubeBuilder>();
	Builder->X = Size.X;
	Builder->Y = Size.Y;
	Builder->Z = Size.Z;
	UActorFactory::CreateBrushForVolumeActor(V, Builder);
	V->SetActorLocation(Box.GetCenter() + FVector(0, 0, 50));
	Nav->OnNavigationBoundsUpdated(V);
	Nav->Build();
	for (TActorIterator<ARecastNavMesh> It(W); It; ++It)
	{
		UE_LOG(LogTemp, Display, TEXT("MaxAIN Recast active=%d pool=%d memory=%u bytes"), It->GetNumActiveTiles(), It->GetNavMeshTilesCount(), It->LogMemUsed());
		return It->GetNumActiveTiles() > 0;
	}
	return false;
}

UClass* UMaxNavEditorTools::GetPointClass()
{
	const auto* Settings = Level();
	return Settings ? Settings->ResolvePointClass(ChosenClass.Get()) : nullptr;
}

void UMaxNavEditorTools::ChooseClass(const UClass* Type)
{
	ChosenClass = const_cast<UClass*>(Type);
}

bool UMaxNavEditorTools::CreateNamedTarget()
{
	auto* Settings = Level();
	auto Picked = Selection();
	if (!Settings || Picked.Num() != 1 || !Picked[0]->bAIN || Picked[0]->Address.IsNone())
	{
		return false;
	}
	auto* Node = Picked[0];
	if (Settings->NavigationPoints.ContainsByPredicate([Node](const auto& Other)
	                                                   { return Other && Other != Node && Other->Address == Node->Address; }))
	{
		return false;
	}
	UClass* Type = GetDefault<UMaxNavProjectSettings>()->WaypointClass.LoadSynchronous();
	if (!Type)
	{
		Type = Node->WaypointBase();
	}
	if (!Type || !Type->IsChildOf(Node->WaypointBase()) || Type->HasAnyClassFlags(CLASS_Abstract | CLASS_Deprecated | CLASS_NewerVersionExists))
	{
		return false;
	}
	const FScopedTransaction Undo(LOCTEXT("NameTarget", "Create named waypoint"));
	FActorSpawnParameters Params;
	Params.ObjectFlags = RF_Transactional;
	Params.OverrideLevel = Settings->GetLevel();
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	auto* Target = Settings->GetWorld()->SpawnActor<AMaxNavWaypointBase>(Type, FTransform(Node->Rotation, Node->Location), Params);
	if (!Target)
	{
		return false;
	}
	Target->Modify();
	Target->Address = Node->Address;
	Target->SetActorLabel(Node->Address.ToString());
	Node->Modify();
	Node->Target = Target;
	Node->bAIN = false;
	Node->SynchronizeTarget(false);
	RefreshMode();
	return true;
}

void UMaxNavEditorTools::ChangeClass()
{
	auto* Settings = Level();
	auto Picked = Selection();
	UClass* Type = GetPointClass();
	if (!Settings || !Type || Picked.Num() != 1 || Picked[0]->GetClass() == Type)
	{
		return;
	}
	UMaxNavPointBase* Old = Picked[0];
	FString Lost;
	for (TFieldIterator<FProperty> It(Old->GetClass()); It; ++It)
	{
		auto* NewProperty = Type->FindPropertyByName(It->GetFName());
		if (It->HasAnyPropertyFlags(CPF_Edit) && (!NewProperty || !It->SameType(NewProperty) ||
		                                          It->HasAnyPropertyFlags(CPF_Transient | CPF_InstancedReference | CPF_ContainsInstancedReference)))
		{
			Lost += It->GetName() + TEXT("  ");
		}
	}
	if (!Lost.IsEmpty() && FMessageDialog::Open(EAppMsgType::YesNo, FText::Format(LOCTEXT("LoseFields", "Discard incompatible properties {0}?"), FText::FromString(Lost))) != EAppReturnType::Yes)
	{
		return;
	}
	const FScopedTransaction Undo(LOCTEXT("ChangeClass", "Change navigation point class"));
	const int32 Index = Settings->NavigationPoints.IndexOfByKey(Old);
	if (Index == INDEX_NONE)
	{
		return;
	}
	Settings->Modify();
	auto* Next = NewObject<UMaxNavPointBase>(Settings, Type, NAME_None, RF_Transactional);
	for (TFieldIterator<FProperty> It(Old->GetClass()); It; ++It)
	{
		auto* Dest = Type->FindPropertyByName(It->GetFName());
		if (Dest && It->SameType(Dest) && !It->HasAnyPropertyFlags(CPF_Transient | CPF_InstancedReference | CPF_ContainsInstancedReference))
		{
			Dest->CopyCompleteValue(Dest->ContainerPtrToValuePtr<void>(Next), It->ContainerPtrToValuePtr<void>(Old));
		}
	}
	Settings->NavigationPoints[Index] = Next;
	for (auto& P : Settings->NavigationPoints)
	{
		if (P->Links.Contains(Old))
		{
			P->Modify();
			for (auto& Link : P->Links)
			{
				if (Link == Old)
				{
					Link = Next;
				}
			}
		}
	}
	Settings->RefreshNavigationMetadata();
	SelectPoints({Next});
}

#undef LOCTEXT_NAMESPACE
