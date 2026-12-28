#pragma once

// UBT defines MAXNAVIGATION_API using platform visibility macros. Standalone C++ tests have no UE headers.
#ifdef MAXNAVIGATION_API
#include "HAL/Platform.h"
#else
#define MAXNAVIGATION_API
#endif

#include <vector>
#include <cstdint>

/** Pure centimetre-space AIN. No actor, collision or global search scratch state. */
namespace MaxAIN
{
struct MAXNAVIGATION_API FPosition
{
	double X = 0, Y = 0, Z = 0;

	double Distance(FPosition Other) const;
};

struct FEdge
{
	int To;
	int Hard = 0;
	int Danger = 0;
	double Penalty = 0.;
};

struct FNode
{
	FPosition Feet;
	int Room = -1;
	std::vector<FEdge> Edges;
	int Danger = 0;
};

enum class EResult : uint8_t
{
	NoStart,
	NoGoal,
	Disconnected,
	Blocked,
	Partial,
	Complete
};

/** Identifies the blocking edge even if there is no traversable prefix. */
struct FRoute
{
	EResult Status = EResult::NoStart;
	std::vector<int> Nodes;
	int BlockedFrom = -1;
	int BlockedTo = -1;
	int Visited = 0;
	double Cost = 0;
	bool bDanger = false;
};

/** Import once in authored order. Recompute groups only after structural edits. */
class MAXNAVIGATION_API FGraph
{
public:
	std::vector<FNode> Nodes;
	std::vector<int> Groups;

	/** Flood reciprocal edges then retain transitive reachability across one-way edges. */
	void Index();

	bool CanReach(int From, int To) const;

	/** Search from one exact waypoint to another, preserving the hard and soft restrictions. */
	FRoute Search(int From, int To) const;

	/** Collect reachable tactical candidates once, excluding hard edges. */
	std::vector<uint8_t> Flood(int From) const;

private:
	std::vector<std::vector<uint8_t>> Reach;
};
} // namespace MaxAIN
