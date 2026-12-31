
#include "map_cpu.h"

#include <cmath>
//_PL全局,k_为.h参数, hw是硬件要用的参数
static type_point xmin_cpu;
static type_point xmax_cpu;
static type_point ymin_cpu;
static type_point ymax_cpu;
static type_point zmin_cpu;
static type_point zmax_cpu;

static int x_dim_cpu;
static int y_dim_cpu;
static int z_dim_cpu;
static int cpu_grid_count;
static type_point unit_cpu;


static void get_min_max(Point* data_set, int data_set_size, Fix& xmin, Fix& ymin, Fix& zmin)
{
	type_point x_max, x_min, y_max, y_min, z_max, z_min;

	x_max = y_max = z_max = -COORD_MAX;
	x_min = y_min = z_min = COORD_MAX;

    bounds_loop:
	for (int i = 0; i < data_set_size; i++)
	{
		type_point data_x = data_set[i].x;
		type_point data_y = data_set[i].y;
		type_point data_z = data_set[i].z;

		//compare x
		if (x_max < data_x)
			x_max = data_x;
		if (x_min > data_x)
			x_min = data_x;

		//compare y
		if (y_max < data_y)
			y_max = data_y;
		if (y_min > data_y)
			y_min = data_y;

		//compare z
		if (z_max < data_z)
			z_max = data_z;
		if (z_min > data_z)
			z_min = data_z;
	}
	//store these min max in a structure for convenient usage
	//My_MaxMin data_set_max_min;
	xmin_cpu = x_min;
	xmax_cpu = x_max;
	ymin_cpu = y_min;
	ymax_cpu = y_max;
	zmin_cpu = z_min;
	zmax_cpu = z_max;

    xmin = x_min;
    ymin = y_min;
    zmin = z_min;
}

static void split_voxel_AABB(type_point split_unit, int& nx, int& ny, int& nz, int& grid_count)
{
    type_point split_unit_local = split_unit;
    unit_cpu = split_unit;

    int x_split_size = ((xmax_cpu - xmin_cpu) / split_unit_local) + 1;
	int y_split_size = ((ymax_cpu - ymin_cpu) / split_unit_local) + 1;
	int z_split_size = ((zmax_cpu - zmin_cpu) / split_unit_local) + 1;

    if (x_split_size > AXIS_MAX)
        x_split_size = AXIS_MAX;
    if (y_split_size > AXIS_MAX)
        y_split_size = AXIS_MAX;
    if (z_split_size > AXIS_MAX)
        z_split_size = AXIS_MAX;

    x_dim_cpu = x_split_size;
	y_dim_cpu = y_split_size;
	z_dim_cpu = z_split_size;

    nx = x_split_size;
	ny = y_split_size;
	nz = z_split_size;

    cpu_grid_count = x_split_size * y_split_size * z_split_size;
    grid_count = cpu_grid_count;
}

void setup_grid(Point* KNN_reference_set, int reference_set_size,
    Fix& xmin, Fix& ymin, Fix& zmin, Fix& unit_hw,
    int& nx, int& ny, int& nz, int& grid_count)
{
    get_min_max(KNN_reference_set, reference_set_size, xmin, ymin, zmin);

    unit_hw = COARSE_SIZE;

    split_voxel_AABB(unit_hw, nx, ny, nz, grid_count);
}

//计算了每个点的hash值，由于是int，因此以1为单位的点会有相同hash值
static void calculate_hash(Point* KNN_reference_set, int* data_set_hash, int ref_count)
{
    for (int i = 0; i < ref_count; i++)
	{
        //copy the point_data to data_x,y,z
        type_point data_x = KNN_reference_set[i].x;
        type_point data_y = KNN_reference_set[i].y;
        type_point data_z = KNN_reference_set[i].z;
        int x_dim = x_dim_cpu;
        int y_dim = y_dim_cpu;
        int z_dim = z_dim_cpu;
        //default x,y,z index as the max index
        int x_index;
        int y_index;
        int z_index;

        if (data_x <= xmin_cpu)
            x_index = 0;
        else
            x_index = (int)((data_x - xmin_cpu) / unit_cpu);
        if (x_index >= x_dim)
            x_index = x_dim - 1;

        if (data_y <= ymin_cpu)
            y_index = 0;
        else
            y_index = (int)((data_y - ymin_cpu) / unit_cpu);
        if (y_index >= y_dim)
            y_index = y_dim - 1;

        if (data_z <= zmin_cpu)
            z_index = 0;
        else
            z_index = (int)((data_z - zmin_cpu) / unit_cpu);
        if (z_index >= z_dim)
            z_index = z_dim - 1;

        //transform 3d index to a 1d index
        int data_hash = x_index * y_dim * z_dim + y_index * z_dim + z_index;
        //因为数据集的hash值是从0开始的，因此需要减去1，因此也不会超过total_voxel_size_PL
        if (data_hash >= cpu_grid_count)
            data_hash = (cpu_grid_count - 1);
        if (data_hash < 0)
            data_hash = 0;

        data_set_hash[i] = data_hash;
    }
}

static void count_points(int* data_hash, int* DSVS_point_num, int ref_count)
{
    for (int i = 0; i < ref_count; i++)
	{
        int temp_hash = data_hash[i];
        DSVS_point_num[temp_hash] = DSVS_point_num[temp_hash] + 1;
    }
}

static void first_indices(int* DSVS_point_num, int* DSVS_first_index, int voxel_count_arg)
{
    DSVS_first_index[0] = 0;
    for (int temp_hash = 1; temp_hash < voxel_count_arg; temp_hash++)
	{
        DSVS_first_index[temp_hash] = DSVS_first_index[temp_hash - 1] + DSVS_point_num[temp_hash - 1];
    }
    DSVS_first_index[voxel_count_arg] =
        DSVS_first_index[voxel_count_arg - 1] + DSVS_point_num[voxel_count_arg - 1];
}

static void reorder(Point* set, int set_size, int* data_hash, int* DSVS_first_index, int* count_point, 
    Point* ordered_point)
{
    for (int i = 0; i < set_size; i++)
    {
        int ordered_point_index;
        int temp_hash = data_hash[i];
        int start_point = DSVS_first_index[temp_hash];

        int count_point_temp = count_point[temp_hash];
        ordered_point_index = start_point + count_point_temp;
        count_point[temp_hash] = count_point_temp + 1;
        
        ordered_point[ordered_point_index] = set[i];
    }
}

void order_queries(Point* KNN_reference_set, int reference_set_size, int* DSVS_point_num, int* DSVS_first_index, 
    Point* DSVS_ordered_set)
{
    int DSVS_hash[reference_set_size];
    int count_point_v[VOXEL_MAX] = {0};

    calculate_hash(KNN_reference_set, DSVS_hash, reference_set_size);
    count_points(DSVS_hash, DSVS_point_num, reference_set_size);
    first_indices(DSVS_point_num, DSVS_first_index, cpu_grid_count);
    reorder(KNN_reference_set, reference_set_size, DSVS_hash, DSVS_first_index, count_point_v, DSVS_ordered_set);
}

void brute_force_search(Point* query_set, int query_set_size, Point* ref_points, int reference_set_size, Point* brute_result)
{
    for(int query_i = 0; query_i < query_set_size; query_i++)
    {
        Point query_point = query_set[query_i];
        Point nearest_point;
        nearest_point.x = 0; nearest_point.y = 0;  nearest_point.z = 0;  //nearest_point.intensity = 0; 

        float current_min_dis = 10000;

        for(int i = 0; i < reference_set_size; i++)
        {
            float this_dis = sqrt( 
                (query_point.x- ref_points[i].x) * (query_point.x- ref_points[i].x) + 
                (query_point.y- ref_points[i].y) * (query_point.y- ref_points[i].y) + 
                (query_point.z- ref_points[i].z) * (query_point.z- ref_points[i].z) 
            );

            if(this_dis < current_min_dis)
            {
                nearest_point.x = ref_points[i].x;
                nearest_point.y = ref_points[i].y;
                nearest_point.z = ref_points[i].z;
                // nearest_point.intensity = ref_points[i].intensity;
                current_min_dis = this_dis;
            }
        }

        brute_result[query_i] = nearest_point;
    }
}

// 比较结果
void compare_result(Point* query_set, int query_set_size, Point* new_query_result, Point* gt_query_result, int & error_count)
{
    for(int i = 0; i < query_set_size; i++)
    {
        if(fabs(gt_query_result[i].x - new_query_result[i].x) > 0.1 || 
            fabs(gt_query_result[i].y - new_query_result[i].y) > 0.1 || 
            fabs(gt_query_result[i].z - new_query_result[i].z) > 0.1 )
        {
            float dis_gt = sqrt( 
                (query_set[i].x- gt_query_result[i].x) * (query_set[i].x- gt_query_result[i].x) + 
                (query_set[i].y- gt_query_result[i].y) * (query_set[i].y- gt_query_result[i].y) + 
                (query_set[i].z- gt_query_result[i].z) * (query_set[i].z- gt_query_result[i].z) 
            );
            if(dis_gt < 1)
            {
                error_count ++;
            }
        }
    }
}
