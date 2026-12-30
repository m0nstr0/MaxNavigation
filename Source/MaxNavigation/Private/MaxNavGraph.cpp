#include "MaxNavGraph.h"

void FMaxNavGraph::IndexConnections()
{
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
