#include "MaxNavGraph.h"
#include "GraphAStar.h"
#include "Algo/Reverse.h"
#include "AI/Navigation/NavQueryFilter.h"
#include "Engine/World.h"
#include "NavLinkCustomComponent.h"

void FMaxNavGraph::DeniedLinks(const UObject* Owner, TSet<int32>& Out) const
{
	check(IsInGameThread());
	for (int32 I = 0; I < LinkOwners.Num(); ++I)
	{
		const auto* Link = LinkOwners[I].Get();
		if (!Link || !Link->IsEnabled() || (Owner && !Link->IsLinkPathfindingAllowed(Owner)))
		{
			Out.Add(I);
		}
	}
}

namespace
{
/** Query-local area overrides and endpoint selection. No writes to the published graph. */
class FWaypointQuery final : public FMaxGraphQueryFilter
{
public:
	FWaypointQuery(const FMaxNavGraph& Graph, const FPathFindingQueryData& Request, const FMaxNavConstraints& Restrictions, UWorld* Scene, const FMaxNavTraversalData& Data)
		: FMaxGraphQueryFilter(Data, Request.QueryFilter), View(Graph), Q(Request), Constraints(Restrictions), World(Scene), Lift(0, 0, Graph.Lift)
	{
	}

	bool Unsafe(FVector A, FVector B) const
	{
		return Constraints.Hazards.ContainsByPredicate([&](const FSphere& Zone)
		{
			return FMath::PointDistToSegmentSquared(Zone.Center, A + Lift, B + Lift) < FMath::Square(Zone.W);
		});
	}

	int32 Ref(int32 I) const
	{
		return Filter && Filter->IsBacktrackingEnabled() ? I + View.Positions.Num() : I;
	}

	bool Connected(int32 A, int32 B) const
	{
		return Ref(A) == A ? View.CanReach(A, B) : View.CanReach(B, A);
	}

	double GetHeuristicScale() const { return Filter ? Filter->GetHeuristicScale() * MinimumCost : 1.; }
	double GetHeuristicCost(int32 A, int32 B) const
	{
		return FVector::Distance(View.Positions[View.Index(A)], View.Positions[View.Index(B)]);
	}
	uint32 GetMaxSearchNodes() const { return Filter && !bFlood ? Filter->GetMaxSearchNodes() : MAX_uint32; }
	double GetCostLimit() const { return Q.CostLimit; }
	bool WantsPartialSolution() const { return Q.bAllowPartialPaths; }
	bool ShouldIncludeStartNodeInPath() const { return true; }

	// A normal link and a smart link can connect the same two points. Retain the cheapest allowed one.
	bool Evaluate(int32 From, int32 To, double& Best, int32& Link, FName* Barrier = nullptr) const
	{
		const FVector A = View.Positions[View.Index(From)];
		const FVector B = View.Positions[View.Index(To)];
		Best = TNumericLimits<double>::Max();
		const int32 Target = View.Index(To);
		for (const auto& Edge : View.Edges(From))
		{
			if (Edge.To != Target || (Edge.Link >= 0 && Constraints.DeniedLinks && Constraints.DeniedLinks->Contains(Edge.Link)))
			{
				continue;
			}
			const auto& Segment = View.Segments[Edge.Segment];
			const bool bLink = Edge.AreaId != INDEX_NONE;
			double Cost;
			if (!BlockedEdge(Edge.Segment, Target == Segment.A, Segment.Length, Cost, Barrier, bLink ? Edge.AreaId : RECAST_DEFAULT_AREA, Edge.Flags, bLink) && Cost < Best)
			{
				Best = Cost;
				Link = Edge.Link;
			}
			if (!View.bHasLinks)
			{
				break;
			}
		}
		return Best < TNumericLimits<double>::Max();
	}

	bool IsTraversalAllowed(int32 From, int32 To) const
	{
		int32 Link = INDEX_NONE;
		FName Barrier;
		if (!Evaluate(From, To, LastCost, Link, &Barrier))
		{
			if (!bFlood)
			{
				RejectedBounds += View.Positions[View.Index(From)];
				RejectedBounds += View.Positions[View.Index(To)];
				// A door one floor down may look closer in 3D but be a long walk away.
				// Rank reachable approaches by cost already paid plus the remaining estimate.
				const double Remaining = GetHeuristicCost(From, Goal);
				if (Search && GetHeuristicCost(To, Goal) < Remaining)
				{
					const auto* Node = Search->NodePool.Find(From);
					const double Estimate = Node->TraversalCost + Remaining * GetHeuristicScale();
					if (Estimate < BestApproach || (Estimate == BestApproach && Remaining < Nearest))
					{
						BestApproach = Estimate;
						Nearest = Remaining;
						StoppedAt = From;
						Reason = Barrier;
					}
				}
			}
			return false;
		}
		if (!bAllowDanger && Unsafe(View.Positions[View.Index(From)], View.Positions[View.Index(To)]))
		{
			bSkipped = true;
			return false;
		}
		LastEdge = FIntPoint(From, To);
		return true;
	}

	double GetTraversalCost(int32 From, int32 To) const
	{
		if (LastEdge != FIntPoint(From, To))
		{
			int32 Link = INDEX_NONE;
			Evaluate(From, To, LastCost, Link);
		}
		return LastCost;
	}

	// State belongs to a single search pass, never to a graph shared by worker threads.
	bool bAllowDanger = false;
	bool bFlood = false;
	int32 Goal = INDEX_NONE;
	mutable double LastCost = 0.;
	mutable FIntPoint LastEdge = FIntPoint(-1, -1);
	mutable bool bSkipped = false;
	FGraphAStar<FMaxNavGraph>* Search = nullptr;
	mutable double BestApproach = TNumericLimits<double>::Max();
	mutable double Nearest = TNumericLimits<double>::Max();
	mutable int32 StoppedAt = INDEX_NONE;
	mutable FName Reason;
	mutable FBox RejectedBounds{ForceInit};

	/** Geometry is probed on the game thread only. Both paths use the same area and hazard masks. */
	bool Clear(FVector A, FVector B, bool Leaving = false, double* Cost = nullptr) const
	{
		if (A.Equals(B, 1.))
		{
			return true;
		}
		if (Blocked(A, B, Leaving, Cost))
		{
			return false;
		}
		if (!World)
		{
			return true;
		}
		const FVector From = A + Lift + FVector(0, 0, Leaving && View.Rules ? View.StartLift : 0.);
		const FCollisionObjectQueryParams Geometry(ECC_WorldStatic);
		return !World->LineTraceTestByObjectType(From, B + Lift, Geometry) &&
		       !World->SweepTestByObjectType(From, B + Lift, FQuat::Identity, Geometry, FCollisionShape::MakeSphere(View.ProbeRadius));
	}

	int32 Anchor(FVector Feet, int32 Source = INDEX_NONE) const
	{
		const bool Start = Source == INDEX_NONE;
		const double Radius = Start ? View.StartRadius : View.GoalRadius;
		if (!Start && !Constraints.Exact.IsNone())
		{
			return View.Addresses.FindRef(Constraints.Exact, INDEX_NONE);
		}
		if (!View.Rules)
		{
			return View.Closest(Feet, FVector(Radius, Radius, View.Height));
		}

		TSet<int32> Groups;
		View.Rules->GroupsAt(Feet + Lift, Groups);
		struct FCandidate { int32 Index; double Distance; };
		TArray<FCandidate, TInlineAllocator<64>> Candidates;
		for (int32 I = 0; I < View.Positions.Num(); ++I)
		{
			const FVector P = View.Positions[I];
			const double D = FVector::DistSquared(Feet, P);
			if (D <= 1. && (!Start || Constraints.Deferred.IsNone() || View.Names[I] != Constraints.Deferred) &&
			    (!Start || !Blocked(Feet, P)))
			{
				return I;
			}
			if (!Groups.IsEmpty() && View.Groups.IsValidIndex(I) && View.Groups[I] >= 0 && !Groups.Contains(View.Groups[I]))
			{
				continue;
			}
			if (!Start && (D >= FMath::Square(Radius) || !Connected(Source, I)))
			{
				continue;
			}
			if (Groups.IsEmpty() && (D > FMath::Square(View.StartRadius) || FMath::Abs(Feet.Z - P.Z) >= View.Height))
			{
				continue;
			}
			Candidates.Add({I,D});
		}
		Candidates.StableSort([](const FCandidate& A, const FCandidate& B){ return A.Distance < B.Distance; });
		const bool Escaping = Start && Unsafe(Feet, Feet);
		int32 Backup = INDEX_NONE;
		for (const auto& C : Candidates)
		{
			const int32 I = C.Index;
			if (!Clear(Feet, View.Positions[I], Start))
			{
				continue;
			}
			if ((!Escaping && Unsafe(Feet, View.Positions[I])) ||
				(Start && ((!Constraints.Deferred.IsNone() && Constraints.Deferred == View.Names[I]) || View.Edges(Ref(I)).IsEmpty())))
			{
				if (Backup < 0)
				{
					Backup = I;
				}
				continue;
			}
			return I;
		}
		return Backup >= 0 || Start || Candidates.IsEmpty() ? Backup : Candidates[0].Index;
	}

	const FMaxNavGraph& View;
	const FPathFindingQueryData& Q;
	const FMaxNavConstraints& Constraints;
	UWorld* World;
	FVector Lift;
};
}

TBitArray<> FMaxNavGraph::Reachable(const FPathFindingQueryData& Q, const FMaxNavConstraints& Constraints, UWorld* World, const FMaxNavTraversalData& Areas) const
{
	FWaypointQuery Visit(*this, Q, Constraints, World, Areas);
	TBitArray<> Out(false, Positions.Num());
	const int32 A = Visit.Anchor(Q.StartLocation);
	if (A >= 0 && Visit.Clear(Q.StartLocation, Positions[A], true))
	{
		Visit.bFlood = true;
		Visit.bAllowDanger = true;
		FGraphAStar<FMaxNavGraph> Search(*this);
		Search.FloodFrom(Visit.Ref(A), Visit);
		for (const auto& Node : Search.NodePool)
		{
			const int32 I = Index(Node.NodeRef);
			Out[I] = Node.TraversalCost < TNumericLimits<double>::Max() && !Visit.Unsafe(Positions[I], Positions[I]);
		}
	}
	return Out;
}

FMaxNavLeg FMaxNavGraph::Route(const FPathFindingQueryData& Q, const FMaxNavConstraints& Constraints, UWorld* World, const FMaxNavTraversalData& Areas, bool bProbe) const
{
	FMaxNavLeg Result;
	FWaypointQuery Visit(*this, Q, Constraints, World, Areas);
	const int32 A = Visit.Anchor(Q.StartLocation);
	if (A < 0 || !Visit.Clear(Q.StartLocation, Positions[A], true))
	{
		return Result;
	}
	Result.Info.Source = Names[A];
	const int32 B = Visit.Anchor(Q.EndLocation, A);
	if (B < 0)
	{
		return Result;
	}
	Result.Info.Destination = Names[B];
	if (!Visit.Connected(A, B))
	{
		return Result;
	}

	const int32 Start = Visit.Ref(A);
	Visit.Goal = Visit.Ref(B);
	Visit.bAllowDanger = Visit.Unsafe(Positions[A], Positions[A]) || Visit.Unsafe(Positions[B], Positions[B]);
	FGraphAStar<FMaxNavGraph> Search(*this);
	Visit.Search = &Search;
	FMaxNavLeg Prefix;
	for (;;)
	{
		TArray<int32> Path;
		const auto Status = Search.FindPath(Start, Visit.Goal, Visit, Path);
		Result.Info.Visited += Search.NodePool.Num();
		if (Status == EGraphAStarResult::InfiniteLoop || Status == EGraphAStarResult::SearchFail)
		{
			return Result;
		}
		Result.bComplete = !Path.IsEmpty() && Path.Last() == Visit.Goal;
		if (bProbe)
		{
			// FGraphAStar produces indices. Skip path point, cost, partial-prefix and link materialization.
			if (Result.bComplete)
			{
				Result.bComplete = Visit.Clear(Positions[B], Q.EndLocation);
				return Result;
			}
			if (!Visit.bSkipped || Visit.bAllowDanger)
			{
				return Result;
			}
			Visit.bAllowDanger = true;
			continue;
		}
		if (!Result.bComplete)
		{
			Result.Info.RejectedBounds = Visit.RejectedBounds;
		}
		if (!Result.bComplete && Visit.StoppedAt != INDEX_NONE)
		{
			// For a blocked door prefer the reachable approach to the rejected edge over a point behind a wall.
			Result.Info.Barrier = Visit.Reason;
			Path.Reset();
			if (Q.bAllowPartialPaths)
			{
				for (auto* Node = Search.NodePool.Find(Visit.StoppedAt); Node; )
				{
					Path.Add(Node->NodeRef);
					Node = Node->ParentNodeIndex == INDEX_NONE ? nullptr : &Search.NodePool[Node->ParentNodeIndex];
				}
				Algo::Reverse(Path);
			}
		}
		if (!Result.bComplete && !Prefix.Points.IsEmpty())
		{
			return Prefix;
		}
		if (!Path.IsEmpty() && (Result.bComplete || Q.bAllowPartialPaths))
		{
			Result.Info.bDanger = Visit.bAllowDanger;
			Result.Points.Emplace(Q.StartLocation);
			Result.CumulativeCosts.Add(0.);
			double Offset = 0.;
			Visit.Blocked(Q.StartLocation, Positions[A], true, &Offset);
			for (int32 K = 0; K < Path.Num(); ++K)
			{
				const int32 I = Index(Path[K]);
				if (K > 0 && bHasLinks)
				{
					int32 Link = INDEX_NONE;
					double Cost;
					Visit.Evaluate(Path[K-1], Path[K], Cost, Link);
					if (LinkIds.IsValidIndex(Link))
					{
						Result.Points.Last().CustomNavLinkId = LinkIds[Link];
					}
				}
				Result.Cost = Offset + (K ? Search.NodePool.Find(Path[K])->TraversalCost : 0.);
				if (!Result.Points.Last().Location.Equals(Positions[I], 1.))
				{
					Result.Points.Emplace(Positions[I]);
					Result.CumulativeCosts.Add(Result.Cost);
				}
				Result.Points.Last().NodeRef = NavNodeRef(I + 1);
			}
		}
		if (Result.bComplete || !Visit.bSkipped || Visit.bAllowDanger)
		{
			break;
		}
		// A complete hazardous detour takes precedence over a safe partial path.
		Prefix = MoveTemp(Result);
		Result = {};
		Result.Info.Source = Names[A];
		Result.Info.Destination = Names[B];
		Result.Info.Visited = Prefix.Info.Visited;
		Visit.bAllowDanger = true;
		Visit.StoppedAt = INDEX_NONE;
		Visit.Reason = NAME_None;
		Visit.BestApproach = TNumericLimits<double>::Max();
		Visit.Nearest = TNumericLimits<double>::Max();
	}
	if (Result.bComplete && !Result.Points.Last().Location.Equals(Q.EndLocation, 1.))
	{
		Result.bComplete = Visit.Clear(Positions[B], Q.EndLocation);
		if (Result.bComplete)
		{
			double Tail = 0.;
			Visit.Blocked(Positions[B], Q.EndLocation, false, &Tail);
			Result.Cost += Tail;
			Result.Points.Emplace(Q.EndLocation);
			Result.CumulativeCosts.Add(Result.Cost);
		}
	}

	// Shorten only endpoint connectors. Never cut through a directed portal or a penalized leg.
	if (Rules && Result.bComplete && Constraints.Hazards.IsEmpty() && !bHasLinks)
	{
		auto Trim = [&](int32 I)
		{
			const FVector From = Result.Points[I - 1].Location;
			const FVector To = Result.Points[I + 1].Location;
			double DirectCost = 0.;
			const double OriginalCost = Result.CumulativeCosts[I + 1] - Result.CumulativeCosts[I - 1];
			if (FMath::Abs(To.Z - From.Z) <= FlatTolerance && Visit.Clear(From, To, false, &DirectCost) && DirectCost <= OriginalCost)
			{
				const double Saved = OriginalCost - DirectCost;
				Result.Points.RemoveAt(I);
				Result.CumulativeCosts.RemoveAt(I);
				for (int32 J = I; J < Result.Points.Num(); ++J)
				{
					Result.CumulativeCosts[J] -= Saved;
				}
				Result.Cost -= Saved;
			}
		};
		if (Result.Points.Num() >= 3 && !Result.Points.Last().NodeRef)
		{
			Trim(Result.Points.Num() - 2);
		}
		if (Result.Points.Num() >= 3 && !Result.Points[0].NodeRef && FVector::DistSquared(Q.StartLocation, Result.Points[2].Location) <
			FVector::DistSquared(Positions[A], Result.Points[2].Location))
		{
			Trim(1);
		}
	}
	return Result;
}
