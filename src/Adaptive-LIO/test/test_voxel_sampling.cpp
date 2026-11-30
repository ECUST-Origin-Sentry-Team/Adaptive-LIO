#include "common/utility.h"

#include <array>
#include <iostream>
#include <stdexcept>

namespace {

void Check(bool ok, const char* message) {
    if (!ok) {
        throw std::runtime_error(message);
    }
}

}  // namespace

int main() {
    try {
        std::vector<point3D> frame;
        sub_sample_frame(frame, 1.0);
        Check(frame.empty(), "empty frame produced a point");

        frame.resize(1);
        frame.front().timestamp = 42.0;
        sub_sample_frame(frame, 1.0);
        Check(frame.size() == 1 && frame.front().timestamp == 42.0, "single point changed");

        const std::array<double, 8> xs = {2.1, 2.8, -0.1, 1.1, -0.8, 1.9, 0.0, 0.5};
        const std::array<size_t, 4> expected = {0, 2, 3, 6};
        frame.resize(xs.size());
        for (size_t i = 0; i < xs.size(); ++i) {
            frame[i].point = Eigen::Vector3d(xs[i], 0.0, 0.0);
            frame[i].raw_point = Eigen::Vector3d(10.0 + i, 1.0, 0.0);
            frame[i].timestamp = 10.0 + i;
            frame[i].ring = static_cast<int>(i);
        }
        const auto* storage = frame.data();
        sub_sample_frame(frame, 1.0);
        Check(frame.data() == storage, "compaction changed the frame storage");
        Check(frame.size() == expected.size(), "unexpected number of occupied voxels");
        for (size_t i = 0; i < expected.size(); ++i) {
            const size_t source = expected[i];
            Check(frame[i].point.x() == xs[source], "wrong representative or output order");
            Check(frame[i].raw_point.x() == 10.0 + source &&
                  frame[i].timestamp == 10.0 + source &&
                  frame[i].ring == static_cast<int>(source), "representative metadata changed");
        }

        std::cout << "PASS voxel sampling: first representatives, input order and in-place storage\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
