/*
-This file defines the generic interface for a dynamical system (EX: Robot, CircularBuilding...)
-Any concrete model must provide the system dynamics x+ = f(x,u,w).
*/
#pragma once
#include "Types.hpp"

namespace symbolic {
    class DynamicalSystem {
    public:
        virtual Vector nextState(const Vector& x,const Vector& u,const Vector& w) const = 0;
        virtual std::size_t stateDimension() const = 0;
        virtual std::size_t inputDimension() const = 0;
        virtual std::size_t disturbanceDimension() const = 0;
        virtual ~DynamicalSystem() = default;
    };
}