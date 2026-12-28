#include "MaxNavGraph.h"

#include "MaxNavProjectSettings.h"
#include "MaxNavLevel.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"
#include "Misc/ScopedSlowTask.h"
#include "Misc/App.h"

#define LOCTEXT_NAMESPACE "MaxNavigationLinks"

namespace MaxNavEditing
{
// Sample the editor's static geometry only.
// Chaos substitutes capsule clearance and walkable floor sweeps for the walking agent.
struct FProbe
{
	UWorld* W;
	FCollisionObjectQueryParams Static{ECC_WorldStatic};
	FCollisionQueryParams Params{SCENE_QUERY_STAT(MaxAINConnect), false};
	const UMaxNavProjectSettings& S = *GetDefault<UMaxNavProjectSettings>();

	/** Do not accept floating points on the flat-link fast path. */
	bool HasFloor(FVector At, FVector& Floor) const
	{
		FHitResult Hit;
		if (!W->LineTraceSingleByObjectType(Hit, At + FVector(0, 0, S.StepHeight), At - FVector(0, 0, S.FloorTolerance), Static, Params) ||
		    Hit.bStartPenetrating || Hit.ImpactNormal.Z < S.FloorNormalZ)
		{
			return false;
		}
		Floor = Hit.ImpactPoint;
		return true;
	}

	/** Simulate a directed step sequence, checking vertical and horizontal clearance. */
	bool Walk(FVector A, FVector B) const
	{
		const double Dt = S.TimeStep;
		const int32 Steps = FMath::Max(1, FMath::CeilToInt(FVector::Distance(A, B) / FMath::Max(1.f, S.SampleDistance)));
		const float HalfHeight = FMath::Max(S.CapsuleRadius, S.CapsuleHalfHeight);
		const FCollisionShape Capsule = FCollisionShape::MakeCapsule(S.CapsuleRadius, HalfHeight);
		const FVector Center(0, 0, HalfHeight + S.FloorClearance);
		const FVector Up(0, 0, S.StepHeight);
		double Vz = 0;
		auto Floor = [&](FVector At, double Down, FVector& Out)
		{
			FHitResult Hit;
			if (!W->LineTraceSingleByObjectType(Hit, At + Up, At - FVector(0, 0, Down), Static, Params) || Hit.bStartPenetrating || Hit.ImpactNormal.Z < S.FloorNormalZ)
			{
				return false;
			}
			Out.Z = Hit.ImpactPoint.Z;
			return true;
		};
		if (!Floor(A, S.FloorTolerance, A))
		{
			return false;
		}
		for (int32 Step = 0; Step < Steps; ++Step)
		{
			const FVector To = (B - A).GetSafeNormal2D();
			FVector Next = A + To * FMath::Min(FVector::Dist2D(A, B), (Vz < 0. ? S.FallSpeed : S.WalkSpeed) * Dt);
			Vz -= S.Gravity * Dt;
			if (Floor(Next, FMath::Max(double(S.MinFloorProbe), -Vz * Dt), Next))
			{
				Vz = 0.;
			}
			else
			{
				Next.Z += Vz * Dt;
			}
			const FVector Rise(0, 0, FMath::Max(0., Next.Z - A.Z));
			const FVector Mid = A + Rise;
			auto Blocked = [&](FVector X, FVector Y)
			{
				return W->SweepTestByObjectType(X + Center, Y + Center, FQuat::Identity, Static, Capsule, Params);
			};
			if ((Rise.Z > 0 && Blocked(A, Mid)) || Blocked(Mid, Next))
			{
				return false;
			}
			if (FVector::Dist2D(Next, B) < 0.1 && FMath::Abs(Next.Z - B.Z) <= S.FloorTolerance)
			{
				return true;
			}
			if (FVector::Distance(A, Next) < S.MinProgress)
			{
				return false;
			}
			A = Next;
		}
		return false;
	}

	/** Test a pair once. Direct volume exits can be authored at either end. */
	void Connect(const FPoint& From, const FPoint& To, bool& AB, bool& BA) const
	{
		AB = BA = false;
		const bool AllowForward = From.CanConnect(&To);
		const bool AllowReverse = To.CanConnect(&From);
		if (!AllowForward && !AllowReverse)
		{
			return;
		}
		const FVector A = From.Location;
		const FVector B = To.Location;
		const double D2 = FVector::DistSquared(A, B);
		if (D2 < FMath::Square(S.MinPointDistance) || (S.MaxLinkDistance > 0 && D2 > FMath::Square(S.MaxLinkDistance)))
		{
			return;
		}
		const FVector Z(0, 0, S.ProbeHeight);
		FVector FloorA, FloorB;
		if (W->LineTraceTestByObjectType(A + Z, B + Z, Static, Params) || !HasFloor(A, FloorA) || !HasFloor(B, FloorB))
		{
			return;
		}
		if (FMath::Abs(A.Z - B.Z) <= S.FlatTolerance)
		{
			const float Half = FMath::Max(S.CapsuleRadius, S.CapsuleHalfHeight);
			const FVector Lift(0, 0, Half + S.FloorClearance);
			const bool Clear = !W->SweepTestByObjectType(A + Z, B + Z, FQuat::Identity, Static, FCollisionShape::MakeSphere(S.ProbeRadius), Params) &&
			                   !W->SweepTestByObjectType(FloorA + Lift, FloorB + Lift, FQuat::Identity, Static, FCollisionShape::MakeCapsule(S.CapsuleRadius, Half), Params);
			AB = Clear && AllowForward;
			BA = Clear && AllowReverse;
			return;
		}
		AB = AllowForward && A.Z - B.Z < S.MaxDrop && Walk(A, B);
		BA = AllowReverse && B.Z - A.Z < S.MaxDrop && Walk(B, A);
	}
};

void Inspect(UMaxNavigationSourceData& Settings, TSet<FEdge>& Invalid)
{
	Invalid.Reset();
	const FProbe Probe{Settings.GetWorld()};
	const auto& Points = Settings.NavigationPoints;
	TSet<FPoint*> Members;
	for (FPoint* P : Points)
	{
		Members.Add(P);
	}
	for (FPoint* P : Points)
	{
		if (!IsValid(P))
		{
			continue;
		}
		TSet<FPoint*> Seen;
		for (FPoint* Q : P->Links)
		{
			if (!IsValid(Q) || !Members.Contains(Q) || P == Q || Seen.Contains(Q))
			{
				Invalid.Add({P, Q});
				continue;
			}
			Seen.Add(Q);
			if (P->GetUniqueID() > Q->GetUniqueID() && Q->Links.Contains(P))
			{
				continue;
			}
			bool AB, BA;
			Probe.Connect(*P, *Q, AB, BA);
			if (!AB)
			{
				Invalid.Add({P, Q});
			}
			if (!BA && Q->Links.Contains(P))
			{
				Invalid.Add({Q, P});
			}
		}
	}
}

int32 Rebuild(UMaxNavigationSourceData& Settings, const TArray<FPoint*>& Selection, bool bAll, bool bPreview)
{
	const auto& Points = Settings.NavigationPoints;
	const FProbe Probe{Settings.GetWorld()};
	TMap<FPoint*, int32> Index;
	TSet<int32> Selected;
	for (int32 I = 0; I < Points.Num(); ++I)
	{
		if (!IsValid(Points[I]))
		{
			return -1;
		}
		Index.Add(Points[I], I);
		if (bAll || Selection.Contains(Points[I].Get()))
		{
			Selected.Add(I);
		}
	}
	if (!Selected.Num())
	{
		return 0;
	}
	auto Affected = [&](int32 I, int32 J)
	{
		return Selected.Contains(I) || Selected.Contains(J);
	};
	auto Fixed = [&](int32 I, int32 J)
	{
		return !Affected(I, J);
	};
	TArray<TArray<int32>> Links;
	Links.SetNum(Points.Num());
	for (int32 I = 0; I < Points.Num(); ++I)
	{
		for (FPoint* P : Points[I]->Links)
		{
			if (const auto* J = Index.Find(P); J && I != *J && Fixed(I, *J))
			{
				Links[I].AddUnique(*J);
			}
		}
	}

	// Partial rebuild visits only selected sources and their possible incoming edges.
	FScopedSlowTask Progress(Selected.Num(), LOCTEXT("Probe", "Testing navigation links against static collision"));
	if (Selected.Num() > 1 && !FApp::IsUnattended())
	{
		Progress.MakeDialogDelayed(.5f, true);
	}
	for (int32 I : Selected)
	{
		Progress.EnterProgressFrame();
		if (Progress.ShouldCancel())
		{
			return -1;
		}
		for (int32 J = 0; J < Points.Num(); ++J)
		{
			if (I == J || (J < I && Selected.Contains(J)))
			{
				continue;
			}
			bool AB, BA;
			Probe.Connect(*Points[I], *Points[J], AB, BA);
			if (AB)
			{
				Links[I].AddUnique(J);
			}
			if (BA)
			{
				Links[J].AddUnique(I);
			}
		}
	}

	// Retain fixed edges, then choose closest candidates. Original index breaks ties deterministically.
	const int32 Limit = Probe.S.MaxOutgoingLinks;
	for (int32 I = 0; I < Points.Num(); ++I)
	{
		if (!Selected.Contains(I) && !Links[I].ContainsByPredicate([&](int32 J)
		                                                           { return Selected.Contains(J); }))
		{
			continue;
		}
		Links[I].StableSort([&](int32 A, int32 B)
		                    {
			const bool Keep = Fixed(I, A);
			if (Keep || Fixed(I, B))
			{
				return Keep && !Fixed(I, B);
			}
			const FVector Origin = Points[I]->Location;
			const double DA = FVector::DistSquared(Origin, Points[A]->Location);
			const double DB = FVector::DistSquared(Origin, Points[B]->Location);
			return DA != DB ? DA < DB : A < B; });
		if (Limit > 0 && Links[I].Num() > Limit)
		{
			int32 End = Limit;
			while (End < Links[I].Num() && Fixed(I, Links[I][End]))
			{
				++End;
			}
			Links[I].SetNum(End);
		}
	}

	// AiMarkerCompiler pruning. Keep holes until the final commit so reciprocal removals are safe.
	const double Threshold = FMath::Cos(FMath::DegreesToRadians(double(Probe.S.PruneAngle)));
	auto Cut = [&](int32 I, int32 J)
	{
		if (!Fixed(I, J))
		{
			if (auto* Slot = Links[I].FindByKey(J))
			{
				*Slot = INDEX_NONE;
			}
		}
	};
	for (int32 I = 0; I < Points.Num(); ++I)
	{
		for (int32 Far : Links[I])
		{
			if (Far < 0 || Fixed(I, Far))
			{
				continue;
			}
			const FVector A = Points[Far]->Location - Points[I]->Location;
			for (int32 Near : Links[I])
			{
				if (Near < 0 || Near == Far)
				{
					continue;
				}
				const FVector B = Points[Near]->Location - Points[I]->Location;
				if (B.SizeSquared() < A.SizeSquared() && FVector::DotProduct(A.GetSafeNormal(), B.GetSafeNormal()) > Threshold && Links[Near].Contains(Far))
				{
					Cut(I, Far);
					Cut(Far, I);
					break;
				}
			}
		}
	}

	int32 Count = 0;
	for (int32 I = 0; I < Points.Num(); ++I)
	{
		FPoint* Point = Points[I];
		FNodes Next;
		for (int32 J : Links[I])
		{
			if (J >= 0)
			{
				Next.Add(Points[J]);
			}
		}
		auto Change = [&](FPoint* To, FColor Color)
		{
			++Count;
			if (bPreview && IsValid(To))
			{
				const FVector Lift(0, 0, 35);
				DrawDebugDirectionalArrow(Settings.GetWorld(), Point->Location + Lift, To->Location + Lift, 26, Color, false, 8, 0, 3);
			}
		};
		for (FPoint* P : Point->Links)
		{
			if (!Next.Contains(P))
			{
				Change(P, FColor::Red);
			}
		}
		for (FPoint* P : Next)
		{
			if (!Point->Links.Contains(P))
			{
				Change(P, FColor::Green);
			}
		}
		if (!bPreview && Point->Links != Next)
		{
			Point->Modify();
			Point->Links = MoveTemp(Next);
		}
	}
	return Count;
}
} // namespace MaxNavEditing

#undef LOCTEXT_NAMESPACE
