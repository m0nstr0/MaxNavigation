#include "MaxNavSnapshot.h"
#include "AI/Navigation/NavQueryFilter.h"
#include "Engine/World.h"
#include "NavLinkCustomComponent.h"

void FMaxNavSnapshot::DeniedLinks(const UObject* Owner, TSet<int32>& Out) const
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
class FTraversal final : public MaxAIN::ITraversal
{
public:
	FTraversal(const FMaxNavSnapshot& Snapshot, const FMaxNavRequest& Request, UWorld* Scene)
		: View(Snapshot), Q(Request), World(Scene), Lift(0, 0, Snapshot.Mask.Lift), Costs(Request.Filter)
	{
	}

	bool Unsafe(FVector A, FVector B) const
	{
		return Q.Hazards.ContainsByPredicate([&](const FSphere& Zone)
		{
			return FMath::PointDistToSegmentSquared(Zone.Center, A + Lift, B + Lift) < FMath::Square(Zone.W);
		});
	}

	bool Dangerous(int From, int To) const override
	{
		return !Q.Hazards.IsEmpty() && Unsafe(View.Positions[From], View.Positions[To]);
	}

	double Cost(int From, const MaxAIN::FEdge& Edge, double Distance) const override
	{
		if (Edge.Hard || (Veto && (*Veto)(View.Positions[From], View.Positions[Edge.To], false)) || (Edge.Link >= 0 && Q.DeniedLinks && Q.DeniedLinks->Contains(Edge.Link)))
		{
			return -1.;
		}
		double Multiplier = Edge.Penalty;
		double Entry = Edge.Entry;
		if (!Costs.Apply(Edge.AreaId, Edge.Flags, Multiplier, Entry))
		{
			return -1.;
		}
		double Penalty = 0.;
		if (View.Mask.bHasWeightedAreas && View.Mask.Test(View.Positions[From], View.Positions[Edge.To], false, &Penalty, &Costs))
		{
			return -1.;
		}
		return Distance * (1. + Multiplier) + Entry + Penalty;
	}

	/** Geometry is probed on the game thread only. Both paths use the same area and hazard masks. */
	bool Clear(FVector A, FVector B, bool Leaving = false) const
	{
		if (A.Equals(B, 1.))
		{
			return true;
		}
		if ((Veto && (*Veto)(A, B, Leaving)) || View.Mask.Test(A, B, Leaving, nullptr, &Costs))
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
		if (!Start && !Q.Exact.IsNone())
		{
			return View.Addresses.FindRef(Q.Exact, INDEX_NONE);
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
			if (D <= 1. && (!Start || Q.Deferred.IsNone() || View.Names[I] != Q.Deferred) &&
			    (!Start || !View.Mask.Test(Feet, P, false, nullptr, &Costs)))
			{
				return I;
			}
			if (!Groups.IsEmpty() && View.Groups.IsValidIndex(I) && View.Groups[I] >= 0 && !Groups.Contains(View.Groups[I]))
			{
				continue;
			}
			if (!Start && (D >= FMath::Square(Radius) || !View.Graph.CanReach(Source, I)))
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
				(Start && ((!Q.Deferred.IsNone() && Q.Deferred == View.Names[I]) || View.Graph.Nodes[I].Edges.empty())))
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

	const FMaxNavSnapshot& View;
	const FMaxNavRequest& Q;
	UWorld* World;
	FVector Lift;
	FMaxTraversalCosts Costs;
	const FMaxNavRoutePlanner::FBlocked* Veto = nullptr;
};
}

TBitArray<> FMaxNavSnapshot::Reachable(const FMaxNavRequest& Q, UWorld* World) const
{
	FTraversal Visit(*this, Q, World);
	TBitArray<> Out(false, Positions.Num());
	const int32 A = Visit.Anchor(Q.Start);
	if (A >= 0 && Visit.Clear(Q.Start, Positions[A], true))
	{
		const auto Seen = Graph.Flood(A, &Visit);
		for (int32 I = 0; I < Positions.Num(); ++I)
		{
			Out[I] = Seen[I] && !Visit.Dangerous(I, I);
		}
	}
	return Out;
}

FMaxNavResult FMaxNavSnapshot::Route(const FMaxNavRequest& Q, UWorld* World, const FMaxNavRoutePlanner::FBlocked* Veto) const
{
	FMaxNavResult Result;
	FTraversal Visit(*this, Q, World);
	Visit.Veto = Veto;
	const int32 A = Visit.Anchor(Q.Start);
	if (A < 0 || !Visit.Clear(Q.Start, Positions[A], true))
	{
		return Result;
	}
	Result.Info.Source = Names[A];
	const int32 B = Visit.Anchor(Q.Goal, A);
	if (B < 0)
	{
		return Result;
	}
	Result.Info.Destination = Names[B];
	const auto Path = Graph.Search(A, B, &Visit);
	Result.Info.Visited = Path.Visited;
	Result.Info.bDanger = Path.bDanger;
	if (Path.BlockedFrom >= 0)
	{
		Mask.Test(Positions[Path.BlockedFrom], Positions[Path.BlockedTo], false, nullptr, &Visit.Costs, &Result.Info.Barrier);
	}
	if (Path.Nodes.empty())
	{
		return Result;
	}

	Result.Points.Emplace(Q.Start);
	Result.CumulativeCosts.Add(0.);
	const double Offset = FVector::Distance(Q.Start, Positions[A]);
	for (int32 K = 0; K < int32(Path.Nodes.size()); ++K)
	{
		const int32 I = Path.Nodes[K];
		const int32 Link = Path.IncomingLinks[K];
		if (LinkIds.IsValidIndex(Link))
		{
			Result.Points.Last().CustomNavLinkId = LinkIds[Link];
		}
		if (!Result.Points.Last().Location.Equals(Positions[I], 1.))
		{
			Result.Points.Emplace(Positions[I]);
			Result.CumulativeCosts.Add(Offset + Path.CumulativeCosts[K]);
		}
		Result.Points.Last().NodeRef = NavNodeRef(I + 1);
	}
	Result.bComplete = Path.Status == MaxAIN::EResult::Complete;
	Result.Cost = Path.Cost + Offset;
	if (Result.bComplete && !Result.Points.Last().Location.Equals(Q.Goal, 1.))
	{
		Result.bComplete = Visit.Clear(Positions[B], Q.Goal);
		if (Result.bComplete)
		{
			Result.Cost += FVector::Distance(Q.Goal, Positions[B]);
			Result.Points.Emplace(Q.Goal);
			Result.CumulativeCosts.Add(Result.Cost);
		}
	}

	// Shorten only endpoint connectors. Never cut through a directed portal or a penalized leg.
	if (Rules && Result.bComplete && Q.Hazards.IsEmpty() && !bHasLinks && !Mask.bHasWeightedAreas)
	{
		auto Trim = [&](int32 I)
		{
			const FVector From = Result.Points[I - 1].Location;
			const FVector To = Result.Points[I + 1].Location;
			if (FMath::Abs(To.Z - From.Z) <= FlatTolerance && Visit.Clear(From, To))
			{
				const double Saved = Result.CumulativeCosts[I + 1] - Result.CumulativeCosts[I - 1] - FVector::Distance(From, To);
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
		if (Result.Points.Num() >= 3 && !Result.Points[0].NodeRef && FVector::DistSquared(Q.Start, Result.Points[2].Location) <
			FVector::DistSquared(Positions[A], Result.Points[2].Location))
		{
			Trim(1);
		}
	}
	return Result;
}
