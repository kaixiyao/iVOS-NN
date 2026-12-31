#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <limits>
#include <stdexcept>

#include "map_hw.h"

static std::vector<Point> read_test_points(const std::string& path)
{
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot open " + path);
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
    if (points.empty() || points.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        throw std::runtime_error("point count must be positive and fit the runtime int count");
    return points;
}

int main(int argc, char** argv)
{
    try {
    /****************************************** 0. 变量定义 ******************************/
    if (argc != 1 && argc != 3)
        throw std::runtime_error("usage: csim.exe [base_map.txt query_points.txt]");
    const std::string map_path = argc == 3 ? argv[1] :
        "/path/to/data/dataset_map_0_50k_points.txt";
    const std::string query_path = argc == 3 ? argv[2] :
        "/path/to/data/dataset_query_0_3k_points.txt";
    std::vector<Point> reference_points = read_test_points(map_path);
    std::vector<Point> query_points = read_test_points(query_path);
    const int ref_count = static_cast<int>(reference_points.size());
    const int query_count = static_cast<int>(query_points.size());
    // Existing RTL co-simulation reads the declared AXI interface depth.
    // Keep that backing storage without changing the actual point count.
    if (reference_points.size() < static_cast<std::size_t>(REF_DEPTH))
        reference_points.resize(REF_DEPTH);
    Point* KNN_reference_set = reference_points.data();
    Point* KNN_query_set = query_points.data();
    if (query_count > QUERY_MAX)
        throw std::runtime_error("query count exceeds hardware FIFO capacity");

    /********************************************** 2. 建立 数据结构 *******************************************************/
    Fix xmin = 0;
    Fix ymin = 0;
    Fix zmin = 0;
    Fix grid_unit = 0;
    int nx = 0;
    int ny = 0;
    int nz = 0;
    int grid_count = 0;

    setup_grid(
        KNN_reference_set,
        ref_count,
        xmin,
        ymin,
        zmin,
        grid_unit,
        nx,
        ny,
        nz,
        grid_count);

    if (grid_count <= 0 || grid_count > VOXEL_MAX)
        throw std::runtime_error("map grid exceeds hardware state capacity");

    int coarse_capacity = COARSE_BANK_DEPTH;
    int dense_point_capacity = DENSE_BANK_DEPTH;

    std::vector<Point> coarse_bl0(coarse_capacity);
    std::vector<Point> coarse_bl1(coarse_capacity);
    std::vector<Point> dense_bl0(dense_point_capacity);
    std::vector<Point> dense_bl1(dense_point_capacity);
    std::vector<Point> dense_bl2(dense_point_capacity);
    std::vector<Point> dense_bl3(dense_point_capacity);
    std::vector<FixPt> result_hw(QUERY_MAX);
    std::vector<Point> result(query_count);
    std::vector<Point> brute_result(query_count);

    std::vector<int> query_counts(grid_count, 0);
    std::vector<int> query_offsets(grid_count + 1, 0);
    std::vector<Point> q_ordered_set(QUERY_MAX);
    std::vector<int> q_ordered_index(QUERY_MAX, 0);

    order_queries(
        KNN_query_set,
        query_count,
        query_counts.data(),
        query_offsets.data(),
        q_ordered_set.data());

    map_hw(
        result_hw.data(),
        KNN_reference_set,
        q_ordered_set.data(),
        coarse_bl0.data(),
        coarse_bl1.data(),
        dense_bl0.data(),
        dense_bl1.data(),
        dense_bl2.data(),
        dense_bl3.data(),
        ref_count,
        query_count,
        grid_count,
        xmin,
        ymin,
        zmin,
        grid_unit,
        nx,
        ny,
        nz,
        0u);

    for(int i = 0; i < query_count; i++)
    {
        result[i].x = static_cast<float>(result_hw[i].x);
        result[i].y = static_cast<float>(result_hw[i].y);
        result[i].z = static_cast<float>(result_hw[i].z);
    }

    /********************************************** 3. KNN 结果比较 *******************************************************/
    brute_force_search(
        q_ordered_set.data(),
        query_count,
        KNN_reference_set,
        ref_count,
        brute_result.data());

    int error_count = 0;

    compare_result(
        q_ordered_set.data(),
        query_count,
        result.data(),
        brute_result.data(),
        error_count);

    const float accuracy = 1.0f - static_cast<float>(error_count) / query_count;
    std::cout << std::fixed << std::setprecision(6)
              << "accuracy=" << accuracy * 100.0f << "% errors=" << error_count << '\n';
    if (std::getenv("IVOS_MODE_TEST")) {
        auto run = [&](int mode, int points) {
            map_hw(result_hw.data(), KNN_reference_set, q_ordered_set.data(),
                coarse_bl0.data(), coarse_bl1.data(),
                dense_bl0.data(), dense_bl1.data(),
                dense_bl2.data(), dense_bl3.data(),
                points, (mode == REBUILD ? 0 : 1), 1, 0, 0, 0, 2, 1, 1, 1, mode);
        };
        auto expect = [&](float x) {
            if (static_cast<float>(result_hw[0].x) != x)
                throw std::runtime_error("mode test returned a stale or unexpected point");
        };
        for (int i = 0; i < 65; ++i) KNN_reference_set[i] = {i < 32 ? 0.125f : 0.625f, 0, 0};
        run(REBUILD, 65);
        q_ordered_set[0] = {0.3125f, 0, 0};
        run(SEARCH_ONLY, 0); expect(0.125f);
        run(SEARCH_ONLY, 0); expect(0.125f);
        run(SEARCH_ADD, 0);  expect(0.125f);
        run(SEARCH_ONLY, 0); expect(0.3125f);
        KNN_reference_set[0] = {0.625f, 0, 0};
        run(REBUILD, 1);
        run(SEARCH_ONLY, 0); expect(0.625f);
        for (int i = 0; i < 65; ++i) KNN_reference_set[i] = {0.875f, 0, 0};
        run(REBUILD, 65);
        q_ordered_set[0] = {0.125f, 0, 0};
        run(SEARCH_ONLY, 0); expect(0.875f);
        std::cout << "mode checks passed\n";
    }
    return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << std::endl;
        return 1;
    }
}
