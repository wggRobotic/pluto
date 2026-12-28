#pragma once

#include <pluto_common.hpp>

class FootContactEstimator : public Logger, ParameterSpace
{
public:
    FootContactEstimator(std::shared_ptr<ParameterSpaceManager>& pm) : Logger("foot_contact_estimator"), ParameterSpace(pm) {}

    bool create();
};

