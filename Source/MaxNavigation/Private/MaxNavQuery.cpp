#include "MaxNavQuery.h"
#include "AI/Navigation/NavQueryFilter.h"
#include "MaxNavigationData.h"
#include "MaxNavGraph.h"

#include "Trace/Trace.h"
#include "VisualLogger/VisualLogger.h"
#include "ProfilingDebugging/CountersTrace.h"
#include "Misc/CoreDelegates.h"
#include "MaxNavProjectSettings.h"
#include "Components/BrushComponent.h"
#include "Engine/World.h"
#include "Engine/LevelStreaming.h"
#include "EngineUtils.h"
#include "NavigationSystem.h"
#include "Navigation/NavLinkProxy.h"
#include "NavLinkCustomComponent.h"
#include "NavMesh/RecastNavMesh.h"
#include "NavAreas/NavArea_Null.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

DEFINE_LOG_CATEGORY_STATIC(LogMaxNavigation, Log, All);
UE_TRACE_CHANNEL_DEFINE(MaxNavigationChannel);
TRACE_DECLARE_INT_COUNTER(MaxNavAttempts, TEXT("MaxNavigation/Attempts"));
UE_TRACE_EVENT_BEGIN(MaxNavigation, Route)
UE_TRACE_EVENT_FIELD(uint64, Cycle)
UE_TRACE_EVENT_FIELD(uint64, EndCycle)
UE_TRACE_EVENT_FIELD(uint64, World)
UE_TRACE_EVENT_FIELD(uint64, Agent)
UE_TRACE_EVENT_FIELD(uint32, Move)
UE_TRACE_EVENT_FIELD(uint32, Attempt)
UE_TRACE_EVENT_FIELD(uint32, Count)
UE_TRACE_EVENT_FIELD(uint8, Provider)
UE_TRACE_EVENT_FIELD(uint8, Complete)
UE_TRACE_EVENT_END()

FMaxNavPolicy FMaxNavPolicy::Resolve(const UWorld& World, const FVector& Feet, int32 AgentIndex)
{
	const auto* Settings = GetDefault<UMaxNavProjectSettings>();
	const auto* Level = UMaxNavigationSourceData::Find(&World);
	FMaxNavPolicy Result;
	auto Apply = [&](EMaxRouteMode Mode, EMaxRoutePriority Priority)
	{
		if (Mode != EMaxRouteMode::Inherit)
		{
			Result.Mode = Mode;
		}
		if (Priority != EMaxRoutePriority::Inherit)
		{
			Result.Priority = Priority;
		}
	};
	Apply(Settings->Mode, Settings->Priority);
	if (Level)
	{
		Apply(Level->NavigationMode, Level->HybridPriority);
	}
	if (!Level || !Level->HasGraph())
	{
		Result.Mode = EMaxRouteMode::Recast;
	}
	for (TActorIterator<AMaxNavigationVolume> It(&World); It; ++It)
	{
		const auto* Best = Result.Region;
		if (!It->SupportedAgents.Contains(AgentIndex) || !It->EncompassesPoint(Feet) || (Best && It->VolumePriority < Best->VolumePriority))
		{
			continue;
		}
		if (Best && It->VolumePriority == Best->VolumePriority)
		{
			const FBox A = Best->GetBrushComponent()->Bounds.GetBox();
			const FBox B = It->GetBrushComponent()->Bounds.GetBox();
			const bool Nested = A.IsInsideOrOn(B.Min) && A.IsInsideOrOn(B.Max);
			const bool Outside = B.IsInsideOrOn(A.Min) && B.IsInsideOrOn(A.Max);
			if (Nested == Outside)
			{
				Result.bAmbiguous = true;
				if (Best->GetPathName() < It->GetPathName())
				{
					continue;
				}
			}
			else if (!Nested)
			{
				continue;
			}
		}
		else
		{
			Result.bAmbiguous = false;
		}
		Result.Region = *It;
	}
	if (Result.Region)
	{
		Apply(Result.Region->Mode, Result.Region->HybridPriority);
	}
	return Result;
}

FMaxNavLeg FMaxNavGraph::Select(const FMaxNavPolicy& Policy, const FPathFindingQueryData& Query, const FMaxNavConstraints& Constraints, FSearch Graph, FSearch Mesh)
{
	const bool bHybrid = Policy.Mode == EMaxRouteMode::Hybrid;
	const bool bMeshFirst = Policy.Mode == EMaxRouteMode::Recast || (bHybrid && Policy.Priority == EMaxRoutePriority::RecastFirst);
	auto Try = [&](bool bMesh)
	{
		FMaxNavLeg Leg = bMesh ? Mesh(Query, Constraints) : Graph(Query, Constraints);
		Leg.bComplete = Leg.Reached(Query);
		if (Leg.Cost > Query.CostLimit || (!Leg.bComplete && !Query.bAllowPartialPaths))
		{
			Leg = {};
		}
		return Leg;
	};

	auto Result = Try(bMeshFirst);
	if (bHybrid && !Result.bComplete)
	{
		auto Other = Try(!bMeshFirst);
		if (Other.bComplete || Result.GetPoints().IsEmpty())
		{
			Result = MoveTemp(Other);
		}
		Result.bFallback = true;
	}
	return Result;
}

namespace
{
/** Resolve a live Recast instance explicitly, leaving the engine default untouched. */
ARecastNavMesh* MeshFor(UWorld& World, int32 Index)
{
	auto* System = FNavigationSystem::GetCurrent<UNavigationSystemV1>(&World);
	if (System && System->GetSupportedAgents().IsValidIndex(Index))
	{
		return Cast<ARecastNavMesh>(System->GetNavDataForProps(System->GetSupportedAgents()[Index]));
	}
	return nullptr;
}

bool Project(const ARecastNavMesh& Mesh, FVector P, FVector& Out, FSharedConstNavQueryFilter Filter = {}, const UObject* Querier = nullptr)
{
	TArray<FNavLocation> Hits;
	if (!Mesh.ProjectPointMulti(P, Hits, FVector(32, 32, 40), P.Z - 40., P.Z + 40., Filter, Querier) || Hits.IsEmpty())
	{
		return false;
	}
	Hits.Sort([P](const FNavLocation& A, const FNavLocation& B)
	          { return FVector::DistSquared(P, A.Location) < FVector::DistSquared(P, B.Location); });
	Out = Hits[0].Location;
	return !Hits.ContainsByPredicate([Out](const FNavLocation& H)
	                                 { return FMath::Abs(H.Location.Z - Out.Z) > 18.; });
}

} // namespace

int32 FMaxNavPolicy::BuildTransitions(UMaxNavigationSourceData& Level)
{
	auto* Mesh = MeshFor(*Level.GetWorld(), 0);
	if (!Mesh)
	{
		return INDEX_NONE;
	}
	Level.Modify();
	auto& T = Level.Transitions;
	T.RemoveAll([](const auto& E)
	            { return E.bAutomatic; });
	int32 Added = 0;
	const auto* S = GetDefault<UMaxNavProjectSettings>();
	for (const auto& Node : Level.NavigationPoints)
	{
		if (!Node || !Node->NodeId.IsValid() || T.ContainsByPredicate([&](const auto& E)
		                                                              { return E.Point == Node->NodeId; }))
		{
			continue;
		}
		FVector Foot;
		if (!Project(*Mesh, Node->Location, Foot))
		{
			continue;
		}
		const FVector Lift(0, 0, S->CapsuleHalfHeight + S->FloorClearance);
		if (Level.GetWorld()->SweepTestByObjectType(Node->Location + Lift, Foot + Lift, FQuat::Identity, FCollisionObjectQueryParams(ECC_WorldStatic), FCollisionShape::MakeCapsule(S->CapsuleRadius, S->CapsuleHalfHeight)))
		{
			continue;
		}
		auto& Entry = T.AddDefaulted_GetRef();
		Entry.Point = Node->NodeId;
		Entry.Surface = Foot;
		Entry.bAutomatic = true;
		++Added;
	}
	return Added;
}

FMaxNavLeg FMaxNavGraph::Plan(const AMaxNavigationData& Nav, UWorld* World, const FNavAgentProperties& Agent, const FPathFindingQuery& Query, const FPathFindingQueryData& Request, const FMaxNavConstraints& Constraints, const FMaxNavTraversalData& Areas, uint32 MoveId, int32* TestVisited) const
{
	TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavigation_FindRoute);
	const bool bLive = World && !bStreaming;
	const auto PolicyAt = [&](const FVector& Feet)
	{
		return bLive && !Zones.IsEmpty() ? FMaxNavPolicy::Resolve(*World, Feet, AgentIndex) : Resolve(Feet);
	};
	const auto Policy = PolicyAt(Request.StartLocation);
	if (TestVisited && Policy.Mode == EMaxRouteMode::Waypoints && Zones.IsEmpty() && Handoffs.IsEmpty() &&
		Request.CostLimit == TNumericLimits<double>::Max())
	{
		auto Probe = Route(Request, Constraints, World, Areas, true);
		*TestVisited = Probe.Info.Visited;
		return Probe;
	}

	const FMaxGraphQueryFilter Filter(Areas, Request.QueryFilter);
	const UObject* Owner = World ? Query.Owner.Get() : nullptr;
	uint32 Attempt = 0;
	auto Validate = [&](FMaxNavLeg Leg, bool bMesh, uint64 Start) -> FMaxNavLeg
	{
		const auto& Path = Leg.GetPoints();
		if (TestVisited)
		{
			*TestVisited += Leg.Info.Visited;
		}
		// Waypoint edges have already passed the directional area and smart-link checks.
		for (int32 I = 1; (bMesh || !Zones.IsEmpty()) && I < Path.Num(); ++I)
		{
			const FVector A = Path[I - 1].Location;
			const FVector B = Path[I].Location;
			if (bMesh && Filter.Blocked(A, B, I == 1 && A.Equals(Request.StartLocation, 1.)))
			{
				return {};
			}
			if (!Zones.IsEmpty())
			{
				const int32 Count = FMath::Max(1, FMath::CeilToInt(FVector::Distance(A, B) / 30.));
				for (int32 J = 0; J < Count; ++J)
				{
					const auto Mode = PolicyAt(FMath::Lerp(A, B, (J + .5) / Count)).Mode;
					if (Mode == (bMesh ? EMaxRouteMode::Waypoints : EMaxRouteMode::Recast))
					{
						return {};
					}
				}
			}
		}
		if (World)
		{
			++Attempt;
			TRACE_COUNTER_INCREMENT(MaxNavAttempts);
			UE_TRACE_LOG(MaxNavigation, Route, MaxNavigationChannel)
				<< Route.Cycle(Start) << Route.EndCycle(FPlatformTime::Cycles64()) << Route.World(World->GetUniqueID())
				<< Route.Agent(Owner ? Owner->GetUniqueID() : 0) << Route.Move(MoveId)
				<< Route.Attempt(Attempt) << Route.Count(Path.Num()) << Route.Provider(bMesh ? 1 : 0)
				<< Route.Complete(Leg.bComplete ? 1 : 0);
			if (Owner)
			{
				UE_VLOG(Owner, LogMaxNavigation, Verbose, TEXT("Move %u attempt %u %s points=%d complete=%d"), MoveId, Attempt, bMesh ? TEXT("Mesh") : TEXT("Graph"), Path.Num(), Leg.bComplete);
			}
		}
		return Leg;
	};

	auto Points = [&](const FPathFindingQueryData& Part, const FMaxNavConstraints& Options)
	{
		const uint64 Start = FPlatformTime::Cycles64();
		return Validate(Route(Part, Options, World, Areas), false, Start);
	};
	auto Surface = [&](const FPathFindingQueryData& Part, const FMaxNavConstraints&) -> FMaxNavLeg
	{
		const uint64 Start = FPlatformTime::Cycles64();
		// A rejected candidate must not overwrite the caller's active path on repath.
		FPathFindingQuery Raw = Query;
		static_cast<FPathFindingQueryData&>(Raw) = Part;
		Raw.PathInstanceToFill.Reset();
		if (bLive && (!Project(Nav, Part.StartLocation, Raw.StartLocation, Part.QueryFilter, Owner) ||
			(Part.bRequireNavigableEndLocation && !Project(Nav, Part.EndLocation, Raw.EndLocation, Part.QueryFilter, Owner))))
		{
			return Validate({}, true, Start);
		}
		const auto Native = AMaxNavigationData::SearchSurface(Agent, Raw);
		FMaxNavLeg Result;
		if (Native.IsSuccessful() && Native.Path)
		{
			Result.SurfacePath = Native.Path;
			Result.bUsedRecast = true;
			Result.bComplete = !Native.Path->IsPartial();
			Result.Cost = Native.Path->GetCost();
		}
		return Validate(MoveTemp(Result), true, Start);
	};

	auto Direct = Select(Policy, Request, Constraints, Points, Surface);
	if (Direct.bComplete || Handoffs.IsEmpty())
	{
		return Direct;
	}

	TArray<FPortal> Portals;
	for (auto Portal : Handoffs)
	{
		FNavLocation Floor;
		const bool bFound = bLive ? Project(Nav, Portal.Floor, Floor.Location, Request.QueryFilter, Owner) :
			Nav.ARecastNavMesh::ProjectPoint(Portal.Floor, Floor, FVector(32, 32, 40), Request.QueryFilter, nullptr);
		if (bFound && !Floor.Location.ContainsNaN() && FMath::Abs(Floor.Location.Z - Portal.Location.Z) < 45. &&
			FVector::DistSquared2D(Floor.Location, Portal.Location) <= FMath::Square(150.) &&
			!Filter.Blocked(Portal.Location, Floor.Location, false))
		{
			Portal.Floor = Floor.Location;
			Portals.Add(Portal);
		}
	}
	return Compose(Request, Constraints, Policy, MoveTemp(Direct), Portals, Points, Surface);
}


FMaxNavLeg FMaxNavGraph::Compose(const FPathFindingQueryData& Query, const FMaxNavConstraints& Constraints, const FMaxNavPolicy& Policy, FMaxNavLeg Direct, const TArray<FPortal>& Portals, FSearch Points, FSearch Surface)
{
	// Search both endpoints of each portal. An improvement in route cost may reopen a destination.
	struct FState
	{
		FMaxNavLeg Route;
		FVector Feet;
		bool Mesh;
		bool Closed = false;
	};

	TArray<FState> Open;
	TMap<int32, double> BestCost;
	for (bool UseMesh : {false, true})
	{
		if ((UseMesh && Policy.Mode != EMaxRouteMode::Waypoints) || (!UseMesh && Policy.Mode != EMaxRouteMode::Recast))
		{
			Open.Add({{}, Query.StartLocation, UseMesh});
		}
	}
	while (true)
	{
		int32 Best = INDEX_NONE;
		for (int32 I = 0; I < Open.Num(); ++I)
		{
			if (!Open[I].Closed && (Best < 0 || Open[I].Route.Cost < Open[Best].Route.Cost))
			{
				Best = I;
			}
		}
		if (Best < 0)
		{
			return Direct;
		}
		Open[Best].Closed = true;
		const auto Current = MoveTemp(Open[Best]);
		auto Request = Query;
		Request.StartLocation = Current.Feet;
		Request.bAllowPartialPaths = false;
		Request.CostLimit -= Current.Route.Cost;
		auto Try = [&](const FPathFindingQueryData& Q, const FMaxNavConstraints& Options)
		{
			FMaxNavLeg R = Current.Mesh ? Surface(Q, Options) : Points(Q, Options);
			if (!R.Reached(Q))
			{
				return FMaxNavLeg{};
			}
			auto Prefix = Current.Route;
			const auto& Path = R.GetPoints();
			Prefix.bFallback = Direct.bFallback;
			// A repeated seam must carry the outgoing smart-link ID exactly once.
			if (!Prefix.Points.IsEmpty() && Path[0].Location.Equals(Prefix.Points.Last().Location, .01))
			{
				Prefix.Points.Pop();
				if (!Prefix.CumulativeCosts.IsEmpty())
				{
					Prefix.CumulativeCosts.Pop();
				}
			}
			Prefix.Points.Append(Path);
			if (Prefix.Info.Source.IsNone())
			{
				Prefix.Info.Source = R.Info.Source;
			}
			Prefix.Info.Destination = R.Info.Destination;
			Prefix.Info.bDanger |= R.Info.bDanger;
			Prefix.Info.Visited += R.Info.Visited;
			for (int32 K = 0; K < Path.Num(); ++K)
			{
				const double LegCost = R.CumulativeCosts.IsValidIndex(K) ? R.CumulativeCosts[K] :
					(R.SurfacePath ? R.Cost - R.SurfacePath->GetCostFromIndex(K) : R.Cost * K / FMath::Max(1, Path.Num() - 1));
				Prefix.CumulativeCosts.Add(Prefix.Cost + LegCost);
			}
			Prefix.bComplete = true;
			Prefix.Cost += R.Cost;
			Prefix.bUsedRecast |= Current.Mesh;
			return Prefix;
		};
		if (auto Final = Try(Request, Constraints); Final.bComplete)
		{
			return Final;
		}
		for (int32 I = 0; I < Portals.Num(); ++I)
		{
			const auto& T = Portals[I];
			const int32 Key = I * 2 + int32(Current.Mesh);
			if (!(Current.Mesh ? T.Leave : T.Enter))
			{
				continue;
			}
			auto Leg = Request;
			Leg.EndLocation = Current.Mesh ? T.Floor : T.Location;
			auto Options = Constraints;
			Options.Exact = Current.Mesh ? NAME_None : T.Address;
			if (auto Prefix = Try(Leg, Options); Prefix.bComplete)
			{
				const FVector Exit = Current.Mesh ? T.Location : T.Floor;
				if (!Prefix.Points.Last().Location.Equals(Exit, .01))
				{
					Prefix.Points.Emplace(Exit);
					Prefix.CumulativeCosts.Add(Prefix.Cost + FVector::Distance(Exit, Leg.EndLocation));
				}
				Prefix.Cost += FVector::Distance(Exit, Leg.EndLocation);
				if (Prefix.Cost > Query.CostLimit)
				{
					continue;
				}
				Prefix.bComplete = false;
				if (const auto* Seen = BestCost.Find(Key); Seen && *Seen <= Prefix.Cost)
				{
					continue;
				}
				BestCost.Add(Key, Prefix.Cost);
				Open.Add({MoveTemp(Prefix), Exit, !Current.Mesh});
			}
		}
	}
}

FIntVector FMaxNavGraph::Cell(FVector P)
{
	return FIntVector(FMath::FloorToInt(P.X / 400.), FMath::FloorToInt(P.Y / 400.), FMath::FloorToInt(P.Z / 240.));
}

int32 FMaxNavGraph::Closest(FVector P, FVector Extent, FName Exact) const
{
	if (!Exact.IsNone())
	{
		return Addresses.FindRef(Exact, INDEX_NONE);
	}
	if (Positions.IsEmpty() || P.ContainsNaN() || Extent.ContainsNaN())
	{
		return INDEX_NONE;
	}
	const FBox Search(P - Extent, P + Extent);
	if (!Search.Intersect(Bounds))
	{
		return INDEX_NONE;
	}
	const auto Min = Cell(Search.Min.ComponentMax(Bounds.Min));
	const auto Max = Cell(Search.Max.ComponentMin(Bounds.Max));
	double Best = DBL_MAX;
	int32 Index = INDEX_NONE;
	auto Visit = [&](int32 I)
	{
		const double D = FVector::DistSquared(P, Positions[I]);
		if ((D < Best || (D == Best && I < Index)) && Search.IsInsideOrOn(Positions[I]))
		{
			Index = I;
			Best = D;
		}
	};
	if (double(Max.X - Min.X + 1) * (Max.Y - Min.Y + 1) * (Max.Z - Min.Z + 1) > Positions.Num())
	{
		for (int32 I = 0; I < Positions.Num(); ++I)
		{
			Visit(I);
		}
		return Index;
	}
	for (int32 Z = Min.Z; Z <= Max.Z; ++Z)
	{
		for (int32 Y = Min.Y; Y <= Max.Y; ++Y)
		{
			for (int32 X = Min.X; X <= Max.X; ++X)
			{
				if (const auto* Group = Cells.Find(FIntVector(X, Y, Z)))
				{
					for (int32 I : Group->Points)
					{
						Visit(I);
					}
				}
			}
		}
	}
	return Index;
}

FMaxNavPolicy FMaxNavGraph::Resolve(FVector P) const
{
	auto Policy = DefaultPolicy;
	for (const auto& Zone : Zones)
	{
		if (Zone.Box.IsInsideOrOn(P))
		{
			if (Zone.Mode != EMaxRouteMode::Inherit)
			{
				Policy.Mode = Zone.Mode;
			}
			if (Zone.Priority != EMaxRoutePriority::Inherit)
			{
				Policy.Priority = Zone.Priority;
			}
			break;
		}
	}
	return Policy;
}

uint32 FMaxNavGraph::GetLinkSignature(UWorld& World, int32 Agent)
{
	uint32 Signature = 0;
	for (TActorIterator<ANavLinkProxy> It(&World); It; ++It)
	{
		const FTransform Transform = It->GetActorTransform();
		auto Include = [&](const FNavigationLink& Link)
		{
			if (Link.SupportedAgents.Contains(Agent))
			{
				Signature = HashCombineFast(Signature, GetTypeHash(Transform.TransformPosition(Link.Left)));
				Signature = HashCombineFast(Signature, GetTypeHash(Transform.TransformPosition(Link.Right)));
				Signature = HashCombineFast(Signature, uint32(Link.Direction));
				Signature = HashCombineFast(Signature, PointerHash(Link.GetAreaClass()));
			}
		};
		for (const auto& Simple : It->PointLinks)
		{
			Include(Simple);
		}
		if (auto* SmartLink = It->GetSmartLinkComp(); It->bSmartLinkIsRelevant && SmartLink && SmartLink->IsEnabled())
		{
			Signature = HashCombineFast(Signature, GetTypeHash(SmartLink->GetId()));
			Include(SmartLink->GetLinkModifier());
		}
	}
	return Signature;
}

void FMaxNavGraph::Build(UWorld& World, const UMaxNavigationSourceData* Source, int32 Agent,
                            TConstArrayView<TWeakObjectPtr<ULevel>> Fragments, AMaxNavigationData* Provider)
{
	TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavigation_PublishGraph);
	const auto* Settings = GetDefault<UMaxNavProjectSettings>();
	ProbeRadius = Settings->ProbeRadius;
	StartLift = Settings->StartProbeLift;
	FlatTolerance = Settings->FlatTolerance;
	bStreaming = !Fragments.IsEmpty();
	StartRadius = Settings->FallbackSearchRadius;
	GoalRadius = Settings->GoalSearchRadius;
	Height = Settings->FallbackHeight;
	Lift = Settings->ProbeHeight;
	AgentIndex = Agent;
	LinkSignature = GetLinkSignature(World, Agent);
	DefaultPolicy.Mode = Source && Source->HasGraph() ? (Source->NavigationMode == EMaxRouteMode::Inherit ? Settings->Mode : Source->NavigationMode) : EMaxRouteMode::Recast;
	DefaultPolicy.Priority = Source && Source->HybridPriority != EMaxRoutePriority::Inherit ? Source->HybridPriority : Settings->Priority;
	for (TActorIterator<AMaxNavigationVolume> It(&World); It; ++It)
	{
		if (It->SupportedAgents.Contains(Agent))
		{
			Zones.Add({It->GetComponentsBoundingBox(true), It->Mode, It->HybridPriority, It->VolumePriority});
		}
	}
	Zones.StableSort([](const FZone& A, const FZone& B)
	                 { return A.Order == B.Order ? A.Box.GetVolume() < B.Box.GetVolume() : A.Order > B.Order; });
	if (!Source)
	{
		return;
	}
	// Flatten level-local records once, keeping the source UObjects out of the published view.
	TArray<TObjectPtr<UMaxNavPointBase>> Nodes;
	auto Append = [&](const UMaxNavigationSourceData& Fragment, const FTransform& Transform)
	{
		for (const auto& Node : Fragment.NavigationPoints)
		{
			if (Node && !Node->Location.ContainsNaN())
			{
				Nodes.Add(Node);
				Names.Add(Node->Address);
				Positions.Add(Transform.TransformPosition(Node->Location));
			}
		}
		for (const auto& Portal : Fragment.Transitions)
		{
			const auto* P = Fragment.NavigationPoints.FindByPredicate([&](const auto& Node)
			                                                          { return Node && Node->NodeId == Portal.Point; });
			if (P)
			{
				Handoffs.Add({Transform.TransformPosition((*P)->Location), (*P)->Address,
				              Transform.TransformPosition(Portal.Surface), Portal.bEnterMesh, Portal.bLeaveMesh});
			}
		}
	};
	Append(*Source, FTransform::Identity);
	for (const auto& Entry : Fragments)
	{
		auto* Level = Entry.Get();
		const auto* Fragment = UMaxNavigationSourceData::FindOnLevel(Level);
		if (!Fragment || !Fragment->GraphAgents.Contains(Agent))
		{
			continue;
		}
		FTransform Transform = FTransform::Identity;
		for (const ULevelStreaming* Stream : World.GetStreamingLevels())
		{
			if (Stream && Stream->GetLoadedLevel() == Level)
			{
				Transform = Stream->LevelTransform;
				break;
			}
		}
		Append(*Fragment, Transform);
	}
	if (Provider)
	{
		Rules = Provider->BuildAnchorRules(Nodes, Groups);
	}
	TMap<const UMaxNavPointBase*, int32> Indices;
	Outgoing.SetNum(Nodes.Num());
	for (int32 I = 0; I < Nodes.Num(); ++I)
	{
		const auto* Node = Nodes[I].Get();
		const FVector V = Positions[I];
		// Closest() must be ready before the NavLinkProxy pass attaches off-mesh links.
		Cells.FindOrAdd(Cell(V)).Points.Add(I);
		Indices.Add(Node, I);
		if (!Node->Address.IsNone())
		{
			Addresses.FindOrAdd(Node->Address, I);
		}
		Bounds += V;
	}
	auto Edge = [&](int32 A, int32 B)
	{
		Outgoing[A].Add(FEdge{B});
	};
	for (int32 I = 0; I < Nodes.Num(); ++I)
	{
		for (const auto& Link : Nodes[I]->Links)
		{
			if (const auto* To = Indices.Find(Link.Get()))
			{
				Edge(I, *To);
			}
		}
	}
	if (Source->bIncludeStreamingLevels && !Source->LevelLinks.IsEmpty())
	{
		TMap<FGuid, int32> Loaded;
		for (int32 I = 0; I < Nodes.Num(); ++I)
		{
			const FGuid Id = Nodes[I]->NodeId;
			if (Id.IsValid())
			{
				// The same level can be instantiated twice. Never link to an arbitrary instance.
				const bool bDuplicate = Loaded.Contains(Id);
				Loaded.Add(Id, bDuplicate ? INDEX_NONE : I);
			}
		}
		for (const auto& Seam : Source->LevelLinks)
		{
			const int32 From = Loaded.FindRef(Seam.From, INDEX_NONE);
			const int32 To = Loaded.FindRef(Seam.To, INDEX_NONE);
			if (From != INDEX_NONE && To != INDEX_NONE && From != To)
			{
				Edge(From, To);
			}
		}
	}
	for (TActorIterator<ANavLinkProxy> It(&World); It; ++It)
	{
		bHasLinks = true;
		const FTransform Transform = It->GetActorTransform();
		auto Add = [&](const FNavigationLink& Link, UNavLinkCustomComponent* Component)
		{
			const auto* Area = Link.GetAreaClass();
			if (!Link.SupportedAgents.Contains(Agent) || (Area && Area->IsChildOf(UNavArea_Null::StaticClass())))
			{
				return;
			}
			const auto A = Closest(Transform.TransformPosition(Link.Left), FVector(180., 180., 60.));
			const auto B = Closest(Transform.TransformPosition(Link.Right), FVector(180., 180., 60.));
			if (A < 0 || B < 0 || A == B)
			{
				return;
			}
			auto Connect = [&](int32 X, int32 Y)
			{
				Edge(X, Y);
				if (Area && Area->IsChildOf(UNavArea::StaticClass()))
				{
					auto* Region = Area->GetDefaultObject<UNavArea>();
					auto& E = Outgoing[X].Last();
					E.AreaId = Provider ? Provider->GetAreaID(Area) : INDEX_NONE;
					E.Flags = Region->GetAreaFlags();
				}
				if (Component)
				{
					Outgoing[X].Last().Link = LinkIds.Add(Component->GetId());
					LinkOwners.Add(Component);
					Smart.Add(FIntPoint(X, Y), Component->GetId());
				}
			};
			if (Link.Direction != ENavLinkDirection::RightToLeft)
			{
				Connect(A, B);
			}
			if (Link.Direction != ENavLinkDirection::LeftToRight)
			{
				Connect(B, A);
			}
		};
		for (const auto& Link : It->PointLinks)
		{
			Add(Link, nullptr);
		}
		if (auto* C = It->GetSmartLinkComp(); It->bSmartLinkIsRelevant && C)
		{
			const auto Link = C->GetLinkModifier();
			if (C->IsEnabled())
			{
				Add(Link, C);
			}
			else if (It->PointLinks.ContainsByPredicate([&](const FNavigationLink& Simple)
			                                            { return (Simple.Left.Equals(Link.Left, 1.) && Simple.Right.Equals(Link.Right, 1.)) ||
				                                                 (Simple.Left.Equals(Link.Right, 1.) && Simple.Right.Equals(Link.Left, 1.)); }))
			{
				UE_VLOG(*It, LogMaxNavigation, Warning, TEXT("A simple link bypasses the disabled Smart Link on %s"), *It->GetName());
			}
		}
	}
	IndexConnections();
}
