#ifndef MAP_HW_H
#define MAP_HW_H

#include "map_cpu.h"

static const int BUILD_FIFO_DEPTH = 4;
static const int REPLAY_FIFO_DEPTH = 4;

static const int REF_DEPTH = REF_TEST_COUNT;


enum MapMode : unsigned {
    FIRST_BUILD = 0,
    SEARCH_ADD = 1,
    REBUILD = 2,
    SEARCH_ONLY = 3
};

void map_hw(
    FixPt* result_hw,
    Point* ref_points,
    Point* query_set,
    Point* coarse_bl0,
    Point* coarse_bl1,
    Point* dense_bl0,
    Point* dense_bl1,
    Point* dense_bl2,
    Point* dense_bl3,
    int reference_set_size,
    int q_set_size,
    int voxel_count_arg,
    Fix xmin,
    Fix ymin,
    Fix zmin,
    Fix unit_hw,
    int nx,
    int ny,
    int nz,
    unsigned int mode);

#endif
