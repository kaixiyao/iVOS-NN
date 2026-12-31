#ifndef MAP_CPU_H
#define MAP_CPU_H

#include "ap_fixed.h"	//ap_fixed<18,6,AP_TRN_ZERO,AP_SAT>		<W,I,Q,O,N>
#include "ap_int.h"	//ap_int<N> or ap_uint<N>, 1<=N<=1024
#include "hls_stream.h"

typedef float type_point;
typedef ap_fixed<20, 10> Fix;
// typedef float Fix;

typedef ap_fixed<20, 10> Dist;
// typedef float Dist;

typedef ap_uint<32> voxel_int;
typedef ap_uint<6> SortIdx;
typedef ap_uint<7> BlCountT;
typedef ap_uint<6> FineCodeT;
typedef ap_uint<13> HashStateT;

struct Point {
    type_point x;
    type_point y;
    type_point z;
    // float intensity;
};

static const type_point COARSE_SIZE    = 2         ;

static const int VOXEL_MAX    = 350000     ;
static const int HASH_BITS = 19        ;
static const int FINE_BL_COUNT = 64       ;
static const int SCAN_BUDGET = 8;
static const int COARSE_COST = 2;
static const int DENSE_COST = 1;
static const int SCAN_BL_MAX =
    SCAN_BUDGET / COARSE_COST;

static const int BL_CAP     = 64         ;// flat split builder 验证切回 64
static const int CAND_MAX        = 64         ; // 每个查询点的候选点最大数量 32 64 128

static const int REF_TEST_COUNT 	= 3000000   ;// 1100000 - 3051163 - 7000000
static const int QUERY_MAX 		= 10296     ;// 1001 - 3000 - 7296 - 10296
static const int COORD_MAX 	= 500       ;
static const int AXIS_MAX 		= 500       ;
static const int IN_FIFO_DEPTH = 16;
static const int HASH_FIFO_DEPTH = 64;
static const int CAND_FIFO_DEPTH = 1024;
static const int KNN_FIFO_DEPTH = 256;
static const int FLAG_FIFO_DEPTH = 256;
static const int DENSE_GROUP_MAX = 5000 ;
static const int HASH_BANK_DEPTH = 175000;
static const int COARSE_BANK_DEPTH = 175000 * 64;
static const int FINE_PER_BANK = 16;
static const int DENSE_COUNT_DEPTH = 5000 * 16;
static const int DENSE_BANK_DEPTH = 5000 * 16 * 64;
static const int DENSE_BL_MAX = DENSE_GROUP_MAX * FINE_BL_COUNT;

// 函数区
// 功能函数
void brute_force_search(Point* query_set, int query_set_size, Point* ref_points, int reference_set_size, Point* brute_result);
void compare_result(Point* query_set, int query_set_size, Point* new_query_result, Point* gt_query_result, int & error_count);

// 硬件初始化
void setup_grid(Point* KNN_reference_set, int reference_set_size,
    Fix& xmin, Fix& ymin, Fix& zmin, Fix& unit_hw,
    int& nx, int& ny, int& nz, int& grid_count);

// DSVS Init
void order_queries(Point* KNN_reference_set, int reference_set_size, int* DSVS_point_num, int* DSVS_first_index, 
    Point* DSVS_ordered_set);

// HW区
struct FixPt {
    Fix x;
    Fix y;
    Fix z;
};

// 函数
void sort64(Dist* arr, SortIdx* arr_index);

void search_bl(FixPt* result_hw, Point* query_set,
    Point* coarse_bl0, Point* coarse_bl1,
    Point* dense_bl0, Point* dense_bl1,
    Point* dense_bl2, Point* dense_bl3,
    HashStateT* hash_state0, HashStateT* hash_state1,
    BlCountT* dense_count0, BlCountT* dense_count1,
    BlCountT* dense_count2, BlCountT* dense_count3,
    int q_set_size,
    Fix xmin, Fix ymin, Fix zmin, Fix grid_unit,
    voxel_int nx, voxel_int ny, voxel_int nz, voxel_int grid_count, hls::stream<Point>& append_points, int& append_count, bool allow_append);

#endif
