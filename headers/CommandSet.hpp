/*
-This file defines the finite set of admissible control commands.
-It maps symbolic command IDs to their corresponding physical input vectors.
*/
#pragma once
#include "Types.hpp"

namespace symbolic {
    class CommandSet {
    private:
        std::vector<Vector> commands_;
    public:
        explicit CommandSet(std::vector<Vector> commands);
        std::size_t size() const;
        const Vector& command(CommandId sigma) const;
    };
}