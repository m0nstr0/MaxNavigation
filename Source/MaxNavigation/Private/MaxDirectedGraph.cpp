#include "MaxDirectedGraph.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace MaxAIN
{
double FPosition::Distance(FPosition Other) const
{
	const double DX = X - Other.X, DY = Y - Other.Y, DZ = Z - Other.Z;
	return std::sqrt(DX * DX + DY * DY + DZ * DZ);
}

void FGraph::Index()
{
	const int N = int(Nodes.size());
	Groups.assign(N, -1);
	int Count = 0;
	std::vector<int> Queue;
	for (int I = 0; I < N; ++I)
	{
		if (Groups[I] != -1)
		{
			continue;
		}
		Groups[I] = Count;
		Queue.assign(1, I);
		for (size_t K = 0; K < Queue.size(); ++K)
		{
			const int U = Queue[K];
			for (const auto& Edge : Nodes[U].Edges)
			{
				const int V = Edge.To;
				if (Groups[V] != -1)
				{
					continue;
				}
				const auto& Other = Nodes[V].Edges;
				if (std::any_of(Other.begin(), Other.end(), [U](const FEdge& Back)
				                { return Back.To == U; }))
				{
					Groups[V] = Count;
					Queue.push_back(V);
				}
			}
		}
		++Count;
	}
	std::vector<std::vector<int>> Out(Count);
	for (int U = 0; U < N; ++U)
	{
		for (const auto& Edge : Nodes[U].Edges)
		{
			if (Groups[U] != Groups[Edge.To])
			{
				Out[Groups[U]].push_back(Groups[Edge.To]);
			}
		}
	}
	Reach.assign(Count, std::vector<uint8_t>(Count));
	for (int I = 0; I < Count; ++I)
	{
		Queue.assign(1, I);
		Reach[I][I] = 1;
		for (size_t K = 0; K < Queue.size(); ++K)
		{
			for (const int V : Out[Queue[K]])
			{
				if (!Reach[I][V])
				{
					Reach[I][V] = 1;
					Queue.push_back(V);
				}
			}
		}
	}
}

bool FGraph::CanReach(int From, int To) const
{
	return From >= 0 && To >= 0 && From < int(Groups.size()) && To < int(Groups.size()) && Reach[Groups[From]][Groups[To]] != 0;
}

std::vector<uint8_t> FGraph::Flood(int From) const
{
	std::vector<uint8_t> Seen(Nodes.size());
	if (From < 0 || From >= int(Nodes.size()))
	{
		return Seen;
	}
	std::vector<int> Queue{From};
	Seen[From] = 1;
	for (size_t K = 0; K < Queue.size(); ++K)
	{
		for (const auto& Edge : Nodes[Queue[K]].Edges)
		{
			if (!Edge.Hard && !Seen[Edge.To])
			{
				Seen[Edge.To] = 1;
				Queue.push_back(Edge.To);
			}
		}
	}
	return Seen;
}

FRoute FGraph::Search(int From, int To) const
{
	FRoute Result;
	if (From < 0 || From >= int(Nodes.size()))
	{
		return Result;
	}
	if (To < 0 || To >= int(Nodes.size()))
	{
		Result.Status = EResult::NoGoal;
		return Result;
	}
	if (!CanReach(From, To))
	{
		Result.Status = EResult::Disconnected;
		return Result;
	}

	struct FEntry
	{
		int Id;
		double Cost, Score;

		bool operator<(const FEntry& Other) const
		{
			return Score > Other.Score;
		}
	};

	const auto Estimate = [&](int V)
	{ return Nodes[V].Feet.Distance(Nodes[To].Feet); };
	const double Infinity = std::numeric_limits<double>::max();
	std::vector<double> Cost(Nodes.size());
	std::vector<int> Prev(Nodes.size());
	for (int Pass = (Nodes[From].Danger || Nodes[To].Danger) ? 1 : 0; Pass <= 1; ++Pass)
	{
		std::fill(Cost.begin(), Cost.end(), Infinity);
		Cost[From] = 0;
		std::priority_queue<FEntry> Open;
		Open.push({From, 0, Estimate(From)});
		double Closest = Infinity;
		int End = -1;
		while (!Open.empty())
		{
			const FEntry Item = Open.top();
			Open.pop();
			const int U = Item.Id;
			if (Item.Cost > Cost[U])
			{
				continue;
			}
			++Result.Visited;
			if (U == To)
			{
				End = To;
				break;
			}
			for (const FEdge& Edge : Nodes[U].Edges)
			{
				const int V = Edge.To;
				if (Edge.Hard)
				{
					const double H = Estimate(U);
					if (H < Closest)
					{
						Closest = H;
						Result.BlockedFrom = U;
						Result.BlockedTo = V;
					}
					continue;
				}
				if (!Pass && Edge.Danger)
				{
					continue;
				}
				const double Next = Cost[U] + Nodes[U].Feet.Distance(Nodes[V].Feet) + std::max(0., Edge.Penalty);
				if (Next < Cost[V])
				{
					Cost[V] = Next;
					Prev[V] = U;
					Open.push({V, Next, Next + Estimate(V)});
				}
			}
		}
		if (End == To)
		{
			Result.BlockedFrom = Result.BlockedTo = -1;
		}
		else
		{
			End = Result.BlockedFrom;
		}
		if (End < 0)
		{
			continue;
		}
		Result.Status = End == To ? EResult::Complete : EResult::Partial;
		Result.bDanger = Pass != 0;
		Result.Cost = Cost[End];
		for (int I = End;; I = Prev[I])
		{
			Result.Nodes.push_back(I);
			if (I == From)
			{
				break;
			}
		}
		std::reverse(Result.Nodes.begin(), Result.Nodes.end());
		return Result;
	}
	Result.Status = EResult::Blocked;
	return Result;
}
} // namespace MaxAIN
