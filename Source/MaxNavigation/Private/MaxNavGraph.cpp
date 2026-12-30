#include "MaxNavGraph.h"

namespace
{
/** Return false for a broad query so the caller can scan actual segments instead of empty cells. */
template<typename Visitor>
bool VisitCells(const FBox& Box, int32 Limit, Visitor&& Visit)
{
	const FIntVector Lo = FMaxNavGraph::Cell(Box.Min);
	const FIntVector Hi = FMaxNavGraph::Cell(Box.Max);
	const FVector Count = FVector(Hi) - FVector(Lo) + FVector::OneVector;
	if (Count.X * Count.Y * Count.Z > Limit)
	{
		return false;
	}
	for (int32 X = Lo.X; X <= Hi.X; ++X)
	{
		for (int32 Y = Lo.Y; Y <= Hi.Y; ++Y)
		{
			for (int32 Z = Lo.Z; Z <= Hi.Z; ++Z)
			{
				Visit(FIntVector(X, Y, Z));
			}
		}
	}
	return true;
}
}

void FMaxNavGraph::CollectSegments(const FBox& Box, TSet<int32>& Out) const
{
	auto Consider = [&](int32 Id)
	{
		const FSegment& S = Segments[Id];
		const FVector A = Positions[S.A];
		const FVector B = Positions[S.B];
		if (Box.Intersect(FBox(A.ComponentMin(B), A.ComponentMax(B))))
		{
			Out.Add(Id);
		}
	};
	const bool bLocal = VisitCells(Box, FMath::Max(64, Cells.Num()), [&](FIntVector Key)
	{
		if (const FCell* Bucket = Cells.Find(Key))
		{
			for (int32 Id : Bucket->Segments)
			{
				Consider(Id);
			}
		}
	});
	if (!bLocal)
	{
		for (int32 Id = 0; Id < Segments.Num(); ++Id)
		{
			Consider(Id);
		}
		return;
	}
	for (int32 Id : LongSegments)
	{
		Consider(Id);
	}
}

void FMaxNavGraph::IndexConnections()
{
	Segments.Reset();
	LongSegments.Reset();
	for (auto& Pair : Cells)
	{
		Pair.Value.Segments.Reset();
	}
	TMap<FIntPoint, int32> Indices;
	for (int32 I = 0; I < Outgoing.Num(); ++I)
	{
		for (FEdge& Edge : Outgoing[I])
		{
			const FIntPoint Key(FMath::Min(I, Edge.To), FMath::Max(I, Edge.To));
			if (const auto* Id = Indices.Find(Key))
			{
				Edge.Segment = *Id;
				continue;
			}
			const FVector A = Positions[Key.X];
			const FVector B = Positions[Key.Y];
			Edge.Segment = Segments.Add({Key.X, Key.Y, FVector::Distance(A, B)});
			Indices.Add(Key, Edge.Segment);
			const FBox Box(A.ComponentMin(B), A.ComponentMax(B));
			if (!VisitCells(Box, 512, [&](FIntVector KeyCell)
			{
				Cells.FindOrAdd(KeyCell).Segments.Add(Edge.Segment);
			}))
			{
				LongSegments.Add(Edge.Segment);
			}
		}
	}

	// Only mutual links form an island. A drop or one-way door can still lead to a different island.
	Incoming.Reset(Outgoing.Num());
	Incoming.SetNum(Outgoing.Num());
	for (int32 I = 0; I < Outgoing.Num(); ++I)
	{
		for (auto Edge : Outgoing[I])
		{
			const int32 End = Edge.To;
			Edge.To = I;
			Incoming[End].Add(Edge);
		}
	}

	Components.Init(INDEX_NONE, Outgoing.Num());
	int32 Count = 0;
	TArray<int32> Queue;
	for (int32 Start = 0; Start < Outgoing.Num(); ++Start)
	{
		if (Components[Start] != INDEX_NONE)
		{
			continue;
		}
		Queue.Reset();
		Queue.Add(Start);
		Components[Start] = Count;
		for (int32 K = 0; K < Queue.Num(); ++K)
		{
			const int32 From = Queue[K];
			for (const auto& Edge : Outgoing[From])
			{
				if (Components[Edge.To] == INDEX_NONE && Outgoing[Edge.To].ContainsByPredicate(
					[From](const FEdge& Back) { return Back.To == From; }))
				{
					Components[Edge.To] = Count;
					Queue.Add(Edge.To);
				}
			}
		}
		++Count;
	}

	TArray<TArray<int32>> Next;
	Next.SetNum(Count);
	for (int32 I = 0; I < Outgoing.Num(); ++I)
	{
		for (const auto& Edge : Outgoing[I])
		{
			if (Components[I] != Components[Edge.To])
			{
				Next[Components[I]].AddUnique(Components[Edge.To]);
			}
		}
	}
	Reach.SetNum(Count);
	for (int32 I = 0; I < Count; ++I)
	{
		auto& Seen = Reach[I];
		Seen.Init(false, Count);
		Seen[I] = true;
		Queue.Reset();
		Queue.Add(I);
		for (int32 K = 0; K < Queue.Num(); ++K)
		{
			for (int32 J : Next[Queue[K]])
			{
				if (!Seen[J])
				{
					Seen[J] = true;
					Queue.Add(J);
				}
			}
		}
	}
}
