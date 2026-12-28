#include "MaxNavQuery.h"

#include "Trace/Trace.h"
#include "VisualLogger/VisualLogger.h"
#include "ProfilingDebugging/CountersTrace.h"
#include "Misc/CoreDelegates.h"
#include "MaxDirectedGraph.h"
#include "MaxNavProjectSettings.h"
#include "MaxNavObstacles.h"
#include "Components/BrushComponent.h"
#include "Engine/World.h"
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

FNavPathSharedPtr FMaxNavResult::TakePath()
{
	if (SurfacePath.IsValid())
	{
		return MoveTemp(SurfacePath);
	}
	auto Path = MakeShared<FNavigationPath, ESPMode::ThreadSafe>();
	Path->GetPathPoints() = MoveTemp(Points);
	Path->SetIsPartial(!bComplete);
	Path->MarkReady();
	return Path;
}

bool FMaxNavResult::Reached(const FMaxNavRequest& Request) const
{
	return bComplete && !Points.IsEmpty() && FVector::DistSquared(Points.Last().Location, Request.Goal) <= FMath::Square(FMath::Max(0., Request.Tolerance));
}

FMaxNavPolicy FMaxNavRoutePlanner::Resolve(const UWorld& World, const FVector& Feet)
{
	const auto* Settings = GetDefault<UMaxNavProjectSettings>();
	const auto* Level = Cast<AMaxNavWorldSettings>(World.GetWorldSettings());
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
	if (!Level || Level->NavigationPoints.IsEmpty())
	{
		Result.Mode = EMaxRouteMode::Recast;
	}
	for (TActorIterator<AMaxNavigationVolume> It(&World); It; ++It)
	{
		const auto* Best = Result.Region;
		if (!It->EncompassesPoint(Feet) || (Best && It->VolumePriority < Best->VolumePriority))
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

FMaxNavResult FMaxNavRoutePlanner::Select(const FMaxNavPolicy& Policy, const FMaxNavRequest& Query, const FSearch& Graph, const FSearch& Mesh)
{
	const bool Hybrid = Policy.Mode == EMaxRouteMode::Hybrid;
	const bool MeshFirst = Policy.Mode == EMaxRouteMode::Recast || (Hybrid && Policy.Priority == EMaxRoutePriority::RecastFirst);
	FMaxNavResult R = MeshFirst ? Mesh(Query) : Graph(Query);
	R.bComplete = R.Reached(Query);
	if (Hybrid && !R.bComplete)
	{
		FMaxNavResult Other = MeshFirst ? Graph(Query) : Mesh(Query);
		Other.bComplete = Other.Reached(Query);
		if (Other.bComplete || (R.Points.IsEmpty() && Query.bAllowPartial))
		{
			R = MoveTemp(Other);
		}
		R.bFallback = true;
	}
	if (!R.bComplete && !Query.bAllowPartial)
	{
		const bool TriedFallback = R.bFallback;
		R = {};
		R.bFallback = TriedFallback;
	}
	R.RequestedGoal = Query.Goal;
	R.AcceptanceRadius = Query.Tolerance;
	if (R.Segments.IsEmpty() && !R.Points.IsEmpty())
	{
		R.Segments.Add({0, R.Points.Num() - 1, R.bUsedRecast});
	}
	return R;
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

bool Project(const ARecastNavMesh& Mesh, FVector P, FVector& Out)
{
	TArray<FNavLocation> Hits;
	if (!Mesh.ProjectPointMulti(P, Hits, FVector(32, 32, 40), P.Z - 40., P.Z + 40.) || Hits.IsEmpty())
	{
		return false;
	}
	Hits.Sort([P](const FNavLocation& A, const FNavLocation& B)
	          { return FVector::DistSquared(P, A.Location) < FVector::DistSquared(P, B.Location); });
	Out = Hits[0].Location;
	return !Hits.ContainsByPredicate([Out](const FNavLocation& H)
	                                 { return FMath::Abs(H.Location.Z - Out.Z) > 18.; });
}

/** Match link endpoints on the same floor, bounded so an unrelated platform cannot be pulled into the graph. */
int32 Closest(const AMaxNavWorldSettings& Level, FVector Feet, double Range, double Height, FName Exact = NAME_None)
{
	int32 Best = INDEX_NONE;
	double D = FMath::Square(Range);
	for (int32 I = 0; I < Level.NavigationPoints.Num(); ++I)
	{
		const auto* P = Level.NavigationPoints[I].Get();
		if (!P)
		{
			continue;
		}
		if (!Exact.IsNone())
		{
			if (P->Address == Exact)
			{
				return I;
			}
			continue;
		}
		const double Next = FVector::DistSquared(Feet, P->Location);
		if (Next <= D && FMath::Abs(Feet.Z - P->Location.Z) <= Height)
		{
			Best = I;
			D = Next;
		}
	}
	return Best;
}

FMaxNavResult SearchPoints(UWorld& World, const AMaxNavWorldSettings& Level, const FMaxNavRequest& Q, const FMaxNavRoutePlanner::FBlocked& Excluded)
{
	const auto* Config = GetDefault<UMaxNavProjectSettings>();
	const auto* Obstacles = World.GetSubsystem<UMaxNavObstacleSubsystem>();
	const auto& Nodes = Level.NavigationPoints;
	const int32 Start = Closest(Level, Q.Start, Config->FallbackSearchRadius, Config->FallbackHeight);
	const int32 End = Closest(Level, Q.Goal, Config->GoalSearchRadius, Config->FallbackHeight, Q.Exact);
	if (Start < 0 || End < 0)
	{
		return {};
	}
	// Unauthored attachments need an unobstructed approach. Never append a shortcut through a wall.
	auto Clear = [&](const FVector& A, const FVector& B)
	{
		if (A.Equals(B, 1.))
		{
			return true;
		}
		const FVector Lift(0, 0, Config->ProbeHeight);
		return !World.SweepTestByObjectType(A + Lift, B + Lift, FQuat::Identity, FCollisionObjectQueryParams(ECC_WorldStatic),
		                                    FCollisionShape::MakeSphere(Config->ProbeRadius));
	};
	if (!Clear(Q.Start, Nodes[Start]->Location) || !Clear(Nodes[End]->Location, Q.Goal))
	{
		return {};
	}
	MaxAIN::FGraph G;
	G.Nodes.resize(Nodes.Num());
	TMap<const UMaxNavPointBase*, int32> Indices;
	TMap<FIntPoint, FNavLinkId> Smart;
	for (int32 I = 0; I < Nodes.Num(); ++I)
	{
		if (!Nodes[I])
		{
			return {};
		}
		const auto V = Nodes[I]->Location;
		Indices.Add(Nodes[I].Get(), I);
		G.Nodes[I].Feet = {V.X, V.Y, V.Z};
	}
	auto Edge = [&](int32 A, int32 B)
	{
		const FVector X = Nodes[A]->Location, Y = Nodes[B]->Location;
		double Cost = 0;
		const bool Hard = Excluded(X, Y, A == Start && Q.Start.Equals(X, 1.));
		if (!Hard && Obstacles)
		{
			Obstacles->Test(X, Y, false, &Cost);
		}
		G.Nodes[A].Edges.push_back({B, Hard ? 1 : 0, 0, Cost});
	};
	for (int32 I = 0; I < Nodes.Num(); ++I)
	{
		for (const auto& Link : Nodes[I]->Links)
		{
			if (auto* Target = Indices.Find(Link.Get()))
			{
				Edge(I, *Target);
			}
		}
	}
	for (TActorIterator<ANavLinkProxy> It(&World); It; ++It)
	{
		const FTransform Transform = It->GetActorTransform();
		auto Add = [&](const FNavigationLink& Link, UNavLinkCustomComponent* Component)
		{
			const auto* Area = Link.GetAreaClass();
			if (!Link.SupportedAgents.Contains(Q.AgentIndex) || (Area && Area->IsChildOf(UNavArea_Null::StaticClass())) ||
			    (Component && !Component->IsLinkPathfindingAllowed(Q.Owner)))
			{
				return;
			}
			const auto A = Closest(Level, Transform.TransformPosition(Link.Left), 180., 60.);
			const auto B = Closest(Level, Transform.TransformPosition(Link.Right), 180., 60.);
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
					G.Nodes[X].Edges.back().Penalty += FMath::Max(0.f, Region->DefaultCost - 1.f) * FVector::Distance(Nodes[X]->Location, Nodes[Y]->Location) +
					                                   FMath::Max(0.f, Region->GetFixedAreaEnteringCost());
				}
				if (Component)
				{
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
	G.Index();
	const auto Route = G.Search(Start, End);
	if (Route.Nodes.empty())
	{
		return {};
	}
	FMaxNavResult Result;
	Result.Points.Emplace(Q.Start);
	int32 Prev = -1;
	for (const int32 I : Route.Nodes)
	{
		if (const auto* Id = Smart.Find(FIntPoint(Prev, I)))
		{
			Result.Points.Last().CustomNavLinkId = *Id;
		}
		const FVector V = Nodes[I]->Location;
		if (!Result.Points.Last().Location.Equals(V, 1.))
		{
			Result.Points.Emplace(V);
		}
		Prev = I;
	}
	Result.Cost = Route.Cost;
	Result.bComplete = Route.Status == MaxAIN::EResult::Complete;
	if (Result.bComplete && !Result.Points.Last().Location.Equals(Q.Goal, 1.))
	{
		Result.Points.Emplace(Q.Goal);
	}
	return Result;
}
} // namespace

int32 FMaxNavRoutePlanner::BuildTransitions(AMaxNavWorldSettings& Level)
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

FMaxNavResult FMaxNavRoutePlanner::FindWithProviders(UWorld& World, const FMaxNavRequest& Query, const IMaxNavPathProvider& Graph, const IMaxNavPathProvider& Mesh, FBlocked Blocked)
{
	return Find(World, Query, [&Graph](const FMaxNavRequest& R)
	            { return Graph.Search(R); }, MoveTemp(Blocked), [&Mesh](const FMaxNavRequest& R)
	            { return Mesh.Search(R); }, [&Mesh](const FVector& In, FVector& Out)
	            { return Mesh.ProjectFloor(In, Out); });
}

FMaxNavResult FMaxNavRoutePlanner::Find(UWorld& World, const FMaxNavRequest& Query, FSearch Graph, FBlocked Blocked, FSearch SurfaceProvider, TFunction<bool(const FVector&, FVector&)> ProjectFloor)
{
	TRACE_CPUPROFILER_EVENT_SCOPE(MaxNavigation_FindRoute);
	check(IsInGameThread());
	if (!FMath::IsFinite(Query.Tolerance) || Query.Tolerance < 0. || Query.Start.ContainsNaN() || Query.Goal.ContainsNaN() || Query.AgentIndex < 0 || Query.AgentIndex >= 16)
	{
		return {};
	}
	const auto* Level = Cast<AMaxNavWorldSettings>(World.GetWorldSettings());
	const auto* Obstacles = World.GetSubsystem<UMaxNavObstacleSubsystem>();
	auto Excluded = [&](FVector A, FVector B, bool Leave)
	{
		return (Blocked && Blocked(A, B, Leave)) || (Obstacles && Obstacles->Test(A, B, Leave));
	};
	auto* Mesh = MeshFor(World, Query.AgentIndex);
	const bool HasVolumes = bool(TActorIterator<AMaxNavigationVolume>(&World));
	auto Valid = [&](const FMaxNavResult& Result)
	{
		for (int32 I = 1; I < Result.Points.Num(); ++I)
		{
			const FVector A = Result.Points[I - 1].Location, B = Result.Points[I].Location;
			if (Excluded(A, B, I == 1 && A.Equals(Query.Start, 1.)))
			{
				return false;
			}
			if (HasVolumes)
			{
				const int32 N = FMath::Max(1, FMath::CeilToInt(FVector::Distance(A, B) / 30.));
				for (int32 J = 0; J < N; ++J)
				{
					const auto Policy = Resolve(World, FMath::Lerp(A, B, (J + .5) / N));
					if ((Result.bUsedRecast && Policy.Mode == EMaxRouteMode::Waypoints) ||
					    (!Result.bUsedRecast && Policy.Mode == EMaxRouteMode::Recast))
					{
						return false;
					}
				}
			}
		}
		return true;
	};
	uint32 Attempt = 0;
	auto Report = [&](const FMaxNavResult& Result, uint64 Start, bool MeshAttempt)
	{
		++Attempt;
		TRACE_COUNTER_INCREMENT(MaxNavAttempts);
		UE_TRACE_LOG(MaxNavigation, Route, MaxNavigationChannel)
		    << Route.Cycle(Start) << Route.EndCycle(FPlatformTime::Cycles64()) << Route.World(World.GetUniqueID())
		    << Route.Agent(Query.Owner ? Query.Owner->GetUniqueID() : 0) << Route.Move(Query.MoveId)
		    << Route.Attempt(Attempt) << Route.Count(Result.Points.Num()) << Route.Provider(MeshAttempt ? 1 : 0)
		    << Route.Complete(Result.bComplete ? 1 : 0);
		if (Query.Owner)
		{
			UE_VLOG(Query.Owner, LogMaxNavigation, Verbose, TEXT("Move %u attempt %u %s points=%d complete=%d"), Query.MoveId, Attempt, MeshAttempt ? TEXT("Mesh") : TEXT("Graph"), Result.Points.Num(), Result.bComplete);
		}
	};
	auto Points = [&](const FMaxNavRequest& Q) -> FMaxNavResult
	{
		const uint64 Start = FPlatformTime::Cycles64();
		FMaxNavResult R = Graph ? Graph(Q) : Level ? SearchPoints(World, *Level, Q, Excluded)
		                                           : FMaxNavResult{};
		if (!Valid(R))
		{
			R = {};
		}
		Report(R, Start, false);
		return R;
	};
	auto RawSurface = [&](const FMaxNavRequest& Q) -> FMaxNavResult
	{
		FVector Start, Goal;
		if (!Mesh || !Project(*Mesh, Q.Start, Start) || !Project(*Mesh, Q.Goal, Goal))
		{
			return {};
		}
		FPathFindingQuery Path(Q.Owner ? Q.Owner : &World, *Mesh, Start, Goal);
		Path.SetAllowPartialPaths(Q.bAllowPartial);
		const auto Found = FNavigationSystem::GetCurrent<UNavigationSystemV1>(&World)->FindPathSync(Path);
		if (!Found.IsSuccessful() || !Found.Path.IsValid())
		{
			return {};
		}
		FMaxNavResult R;
		R.Points = Found.Path->GetPathPoints();
		R.Cost = Found.Path->GetCost();
		R.bComplete = !Found.Path->IsPartial();
		R.bUsedRecast = true;
		R.SurfacePath = Found.Path;
		return Valid(R) ? R : FMaxNavResult{};
	};
	auto Surface = [&](const FMaxNavRequest& Q)
	{
		const uint64 Start = FPlatformTime::Cycles64();
		auto Result = SurfaceProvider ? SurfaceProvider(Q) : RawSurface(Q);
		Result.bUsedRecast = true;
		if (SurfaceProvider && !Valid(Result))
		{
			Result = {};
		}
		Report(Result, Start, true);
		return Result;
	};
	auto Direct = Select(Resolve(World, Query.Start), Query, Points, Surface);
	if (Direct.bComplete || (!Mesh && !ProjectFloor) || !Level || Level->Transitions.IsEmpty())
	{
		return Direct;
	}

	// A vertex is a real handoff, not a polygon ref. Re-project after tile rebuilds.
	struct FPortal
	{
		const UMaxNavPointBase* Point;
		FVector Floor;
		bool Enter;
		bool Leave;
	};

	TArray<FPortal> Portals;
	for (const auto& T : Level->Transitions)
	{
		const auto* P = Level->NavigationPoints.FindByPredicate([&](const auto& N)
		                                                        { return N && N->NodeId == T.Point; });
		FVector Floor;
		if (P && (ProjectFloor ? ProjectFloor(T.Surface, Floor) : Project(*Mesh, T.Surface, Floor)) && !Floor.ContainsNaN() && FMath::Abs((*P)->Location.Z - Floor.Z) < 45. &&
		    FVector::DistSquared2D((*P)->Location, Floor) <= FMath::Square(150.) && !Excluded((*P)->Location, Floor, false))
		{
			Portals.Add({P->Get(), Floor, T.bEnterMesh, T.bLeaveMesh});
		}
	}

	// Search both endpoints of each portal. An improvement in route cost may reopen a destination.
	struct FState
	{
		FMaxNavResult Route;
		FVector Feet;
		bool Mesh;
		bool Closed = false;
	};

	TArray<FState> Open;
	TMap<int32, double> BestCost;
	const auto Policy = Resolve(World, Query.Start);
	for (bool UseMesh : {false, true})
	{
		if ((UseMesh && Policy.Mode != EMaxRouteMode::Waypoints) || (!UseMesh && Policy.Mode != EMaxRouteMode::Recast))
		{
			Open.Add({{}, Query.Start, UseMesh});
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
		const auto Current = Open[Best];
		auto Request = Query;
		Request.Start = Current.Feet;
		Request.bAllowPartial = false;
		auto Try = [&](FMaxNavRequest Q)
		{
			FMaxNavResult R = Current.Mesh ? Surface(Q) : Points(Q);
			if (!R.Reached(Q))
			{
				return FMaxNavResult{};
			}
			auto Prefix = Current.Route;
			Prefix.RequestedGoal = Query.Goal;
			Prefix.AcceptanceRadius = Query.Tolerance;
			Prefix.bFallback = Direct.bFallback;
			// A repeated seam must carry the outgoing smart-link ID exactly once.
			if (!Prefix.Points.IsEmpty() && R.Points[0].Location.Equals(Prefix.Points.Last().Location, .01))
			{
				Prefix.Points.Pop();
			}
			const int32 First = Prefix.Points.Num();
			Prefix.Points.Append(R.Points);
			Prefix.Segments.Add({First, Prefix.Points.Num() - 1, Current.Mesh});
			Prefix.bComplete = true;
			Prefix.Cost += R.Cost;
			Prefix.bUsedRecast |= Current.Mesh;
			return Prefix;
		};
		if (auto Final = Try(Request); Final.bComplete)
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
			Leg.Goal = Current.Mesh ? T.Floor : T.Point->Location;
			Leg.Exact = Current.Mesh ? NAME_None : T.Point->Address;
			if (auto Prefix = Try(Leg); Prefix.bComplete)
			{
				const FVector Exit = Current.Mesh ? T.Point->Location : T.Floor;
				if (!Prefix.Points.Last().Location.Equals(Exit, .01))
				{
					Prefix.Points.Emplace(Exit);
				}
				Prefix.Cost += FVector::Distance(Exit, Leg.Goal);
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
