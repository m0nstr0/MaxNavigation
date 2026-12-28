#include "MaxTraceTrack.h"

class FMaxNavigationInsightsModule final : public MaxTrace::TModule<false>
{
};

IMPLEMENT_MODULE(FMaxNavigationInsightsModule, MaxNavigationInsights)
