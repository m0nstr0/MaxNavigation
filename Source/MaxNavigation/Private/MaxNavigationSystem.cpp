#include "MaxNavigationSystem.h"
#include "MaxNavigationData.h"
#include "NavSystemConfigOverride.h"
#include "UObject/Package.h"
#include "NavigationPath.h"
#include "MaxNavLevel.h"
#include "MaxNavProjectSettings.h"
#include "Engine/Level.h"
#include "EngineUtils.h"
#include "GameFramework/WorldSettings.h"
#include "Components/BrushComponent.h"

namespace
{
EMaxRouteMode LevelMode(const UWorld& World)
{
	const auto* Source = UMaxNavigationSourceData::Find(&World);
	if (!Source || !Source->HasGraph())
	{
		return EMaxRouteMode::Recast;
	}
	return Source->NavigationMode == EMaxRouteMode::Inherit ? GetDefault<UMaxNavProjectSettings>()->Mode : Source->NavigationMode;
}
}

void UMaxNavigationSystem::Prepare(UWorld* World, const UWorld::InitializationValues Options)
{
	if (!World || !World->PersistentLevel || World->GetNavigationSystem() || (!World->IsGameWorld() && World->WorldType != EWorldType::Editor))
	{
		return;
	}
	const auto* Source = UMaxNavigationSourceData::Find(World);
	bool bRequested = Source && Source->HasGraph();
	const AActor* Existing = nullptr;
	for (const AActor* Actor : World->PersistentLevel->Actors)
	{
		if (IsValid(Actor))
		{
			bRequested |= Actor->IsA<AMaxNavigationVolume>();
			if (Actor->IsA<ANavSystemConfigOverride>() || (Actor->IsA<ANavigationData>() && !Actor->IsA<AMaxNavigationData>()))
			{
				Existing = Actor;
			}
		}
	}
	if (!bRequested)
	{
		return;
	}
	auto* WS = World->GetWorldSettings();
	auto* Base = WS ? WS->GetNavigationSystemConfig() : nullptr;
	if (!Base || Base->NavigationSystemClass.IsNull() || Base->NavigationSystemClass.ResolveClass() == StaticClass())
	{
		return;
	}
	if (Existing || WS->GetNavigationSystemConfigOverride() || Base->GetClass() != UNavigationSystemModuleConfig::StaticClass() ||
	    Base->NavigationSystemClass.ResolveClass() != UNavigationSystemV1::StaticClass())
	{
		UE_LOG(LogNavigation, Display, TEXT("MaxNavigation: kept %s and %s on %s. Review saved navigation before converting this level."),
		       *Base->NavigationSystemClass.ToString(), *GetNameSafe(Existing), *World->GetName());
		return;
	}
	auto* Local = DuplicateObject<UNavigationSystemConfig>(Base, GetTransientPackage());
	Local->NavigationSystemClass = FSoftClassPath(StaticClass());
	WS->SetNavigationSystemConfigOverride(Local);
}

void UMaxNavigationSystem::Configure(const UNavigationSystemConfig& Config)
{
	Super::Configure(Config);
	UClass* Provider = GetDefault<UMaxNavProjectSettings>()->NavigationDataClass.LoadSynchronous();
	if (!Provider || !Provider->IsChildOf(AMaxNavigationData::StaticClass()) || Provider->HasAnyClassFlags(CLASS_Abstract | CLASS_Deprecated))
	{
		Provider = AMaxNavigationData::StaticClass();
	}
	const auto* Graph = UMaxNavigationSourceData::Find(GetWorld());
	for (int32 Index = 0; Index < SupportedAgents.Num(); ++Index)
	{
		auto& Agent = SupportedAgents[Index];
		const bool bParticipates = !Graph || Graph->GraphAgents.Contains(Index);
		if (bParticipates && Agent.GetNavDataClass<ANavigationData>() == ARecastNavMesh::StaticClass())
		{
			Agent.SetNavDataClass(Provider);
			Agent.SetPreferredNavData(Provider);
		}
	}
}

bool UMaxNavigationSystem::UsesSurface(const UWorld& World, int32 AgentIndex)
{
	if (LevelMode(World) != EMaxRouteMode::Waypoints)
	{
		return true;
	}
	for (TActorIterator<AMaxNavigationVolume> It(&World); It; ++It)
	{
		if ((AgentIndex < 0 || It->SupportedAgents.Contains(AgentIndex)) &&
		    (It->Mode == EMaxRouteMode::Hybrid || It->Mode == EMaxRouteMode::Recast))
		{
			return true;
		}
	}
	return false;
}

bool UMaxNavigationSystem::IsThereAnywhereToBuildNavigation() const
{
	const auto* Graph = UMaxNavigationSourceData::Find(GetWorld());
	return (Graph && Graph->HasGraph()) || Super::IsThereAnywhereToBuildNavigation();
}

void UMaxNavigationSystem::CreateCrowdManager()
{
	if (!GetWorld() || UsesSurface(*GetWorld(), INDEX_NONE) ||
	    SupportedAgents.ContainsByPredicate([](const FNavDataConfig& Agent)
	    { const UClass* Type = Agent.GetNavDataClass<ANavigationData>(); return !Type || !Type->IsChildOf(AMaxNavigationData::StaticClass()); }))
	{
		Super::CreateCrowdManager();
	}
}

int UMaxNavigationSystem::GetNavigationBoundsForNavData(const ANavigationData& Data, TArray<FBox>& Out, ULevel* Level) const
{
	if (!Data.IsA<AMaxNavigationData>() || !GetWorld())
	{
		return Super::GetNavigationBoundsForNavData(Data, Out, Level);
	}
	const int32 Agent = GetSupportedAgentIndex(&Data);
	const int32 First = Out.Num();
	TSet<uint32> Exclude;
	for (TActorIterator<AMaxNavigationVolume> It(GetWorld()); It; ++It)
	{
		const auto Mode = It->Mode == EMaxRouteMode::Inherit ? LevelMode(*GetWorld()) : It->Mode;
		if (Mode == EMaxRouteMode::Waypoints)
		{
			Exclude.Add(It->GetUniqueID());
		}
	}
	for (const auto& Bounds : RegisteredNavBounds)
	{
		if (Agent >= 0 && (!Level || Bounds.Level == Level) && Bounds.SupportedAgents.Contains(Agent) && !Exclude.Contains(Bounds.UniqueID))
		{
			Out.Add(Bounds.AreaBox);
		}
	}
	return Out.Num() - First;
}

UMaxNavigationSourceData* UMaxNavigationSystem::GetLevelGraph(const UObject* Context)
{
	return UMaxNavigationSourceData::Find(Context ? Context->GetWorld() : nullptr);
}

bool UMaxNavigationSystem::IsRouteBlocked(const UObject* Context, FVector Start, FVector End)
{
	const auto* Areas = FMaxNavAreas::Get(Context ? Context->GetWorld() : nullptr);
	return Areas && Areas->Test(Start, End, false);
}

void UMaxNavigationSystem::DescribePath(UNavigationPath* Path, bool& bUsedRecast, bool& bFallback)
{
	const auto Result = Path ? Path->GetPath() : nullptr;
	const auto* Route = Result ? Result->CastPath<FMaxNavigationPath>() : nullptr;
	bUsedRecast = Route ? Route->bUsedRecast : Result && Result->CastPath<FNavMeshPath>();
	bFallback = Route && Route->bFallback;
}
