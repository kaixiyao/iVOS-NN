#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "xrt/xrt_bo.h"
#include "xrt/xrt_device.h"
#include "xrt/xrt_kernel.h"
#include "map_hw.h"

using Clock = std::chrono::high_resolution_clock;

static std::vector<Point> read_points(const std::string& path)
{
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("cannot open " + path);

    std::vector<Point> points;
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream row(line);
        Point point;
        if (!(row >> point.x >> point.y >> point.z) ||
            !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
            throw std::runtime_error("invalid point row in " + path);
        points.push_back(point);
    }
    return points;
}

int main(int argc, char** argv)
{
    try {
        if (argc != 2)
            throw std::runtime_error("usage: host.exe xclbin");

        std::cout << std::fixed << std::setprecision(9);
        const std::string map_path = "/path/to/data/dataset_map_0_3000k_points.txt";
        const std::string query_path = "/path/to/data/dataset_query_0_10k_points.txt";
        std::vector<Point> base = read_points(map_path);
        std::vector<Point> query = read_points(query_path);
        if (base.empty() || query.empty())
            throw std::runtime_error("map and query inputs must be nonempty");
        if (base.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()))
            throw std::runtime_error("map point count exceeds runtime int range");
        if (query.size() > static_cast<std::size_t>(QUERY_MAX))
            throw std::runtime_error("query count exceeds hardware FIFO capacity");

        Fix xmin, ymin, zmin, unit;
        int nx, ny, nz, voxel_count;
        const int n_ref = static_cast<int>(base.size());
        const int n_query = static_cast<int>(query.size());
        setup_grid(base.data(), n_ref, xmin, ymin, zmin, unit, nx, ny, nz, voxel_count);
        if (voxel_count <= 0 || voxel_count > VOXEL_MAX)
            throw std::runtime_error("map grid exceeds hardware state capacity");

        xrt::device device("0000:02:00.1");
        const auto uuid = device.load_xclbin(argv[1]);
        xrt::kernel kernel(device, uuid, "map_hw:{spatial_block}");

        xrt::bo output(device, sizeof(FixPt) * QUERY_MAX, kernel.group_id(0));
        xrt::bo input(device, sizeof(Point) * base.size(), kernel.group_id(1));
        xrt::bo queries(device, sizeof(Point) * QUERY_MAX, kernel.group_id(2));
        const std::size_t coarse_bytes = sizeof(Point) *
            static_cast<std::size_t>(COARSE_BANK_DEPTH);
        const std::size_t dense_bytes = sizeof(Point) *
            static_cast<std::size_t>(DENSE_BANK_DEPTH);
        xrt::bo coarse_0(device, coarse_bytes, kernel.group_id(3));
        xrt::bo coarse_1(device, coarse_bytes, kernel.group_id(4));
        xrt::bo dense_0(device, dense_bytes, kernel.group_id(5));
        xrt::bo dense_1(device, dense_bytes, kernel.group_id(6));
        xrt::bo dense_2(device, dense_bytes, kernel.group_id(7));
        xrt::bo dense_3(device, dense_bytes, kernel.group_id(8));

        auto output_map = output.map<FixPt*>();
        for (xrt::bo* bank : {&coarse_0, &coarse_1, &dense_0, &dense_1, &dense_2, &dense_3}) {
            std::memset(bank->map<void*>(), 0, bank->size());
            bank->sync(XCL_BO_SYNC_BO_TO_DEVICE);
        }
        std::fill(output_map, output_map + QUERY_MAX, FixPt{0, 0, 0});
        output.sync(XCL_BO_SYNC_BO_TO_DEVICE);

        std::copy(base.begin(), base.end(), input.map<Point*>());
        input.sync(XCL_BO_SYNC_BO_TO_DEVICE);
        std::vector<int> counts(voxel_count);
        std::vector<int> first(voxel_count + 1);
        std::vector<Point> ordered(query.size());
        order_queries(query.data(), static_cast<int>(query.size()), counts.data(), first.data(),
                      ordered.data());
        std::copy(ordered.begin(), ordered.end(), queries.map<Point*>());
        queries.sync(XCL_BO_SYNC_BO_TO_DEVICE);

        auto run_stage = [&](MapMode mode, const char* label, int ref_count, int query_count) {
            const auto start = Clock::now();
            auto run = kernel(output, input, queries, coarse_0, coarse_1, dense_0, dense_1,
                              dense_2, dense_3, ref_count, query_count, voxel_count,
                              xmin, ymin, zmin, unit, nx, ny, nz, static_cast<unsigned>(mode));
            run.wait();
            const auto elapsed = std::chrono::duration<double, std::milli>(Clock::now() - start);
            std::cout << '[' << label << "] execution_ms=" << elapsed.count() << std::endl;
        };

        std::vector<Point> truth(n_query);
        std::vector<Point> result(n_query);
        auto report_accuracy = [&](const char* label) {
            output.sync(XCL_BO_SYNC_BO_FROM_DEVICE);
            for (int i = 0; i < n_query; ++i) {
                result[i] = {static_cast<float>(output_map[i].x),
                             static_cast<float>(output_map[i].y),
                             static_cast<float>(output_map[i].z)};
            }
            int errors = 0;
            compare_result(ordered.data(), n_query, result.data(), truth.data(), errors);
            const float accuracy = 1.0f - static_cast<float>(errors) / n_query;
            std::cout << "[ACCURACY] mode=" << label << " host_compare_result=" << accuracy
                      << " errors=" << errors << std::endl;
        };

        run_stage(FIRST_BUILD, "BUILD", n_ref, 0);
        run_stage(SEARCH_ONLY, "SEARCH_ONLY", 0, n_query);
        brute_force_search(ordered.data(), n_query, base.data(), n_ref, truth.data());
        report_accuracy("SEARCH_ONLY");

        run_stage(REBUILD, "REBUILD", n_ref, 0);
        run_stage(SEARCH_ADD, "SEARCH_UPDATE", 0, n_query);
        report_accuracy("SEARCH_UPDATE");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "ERROR: " << error.what() << '\n';
        return 1;
    }
}
