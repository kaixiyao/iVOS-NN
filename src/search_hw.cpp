#include "map_cpu.h"

static const int DENSE_TAG = BL_CAP + 1;

static inline int hash_state_addr(int hash)
{
#pragma HLS INLINE
    return hash >> 1;
}

static inline HashStateT get_hash_state(
    HashStateT* hash_state0,
    HashStateT* hash_state1,
    int hash)
{
#pragma HLS INLINE
    int addr = hash_state_addr(hash);
    if((hash & 1) == 0)
    {
        return hash_state0[addr];
    }
    return hash_state1[addr];
}

static inline int dense_count_addr(int dense_block_index)
{
#pragma HLS INLINE
    int dense_base = dense_block_index >> 6;
    int fine_code = dense_block_index & 63;
    int local_fine = fine_code >> 2;
    return dense_base * FINE_PER_BANK + local_fine;
}

static inline BlCountT get_dense_count(
    BlCountT* dense_count0,
    BlCountT* dense_count1,
    BlCountT* dense_count2,
    BlCountT* dense_count3,
    int dense_block_index)
{
#pragma HLS INLINE
    int bank = dense_block_index & 3;
    int addr = dense_count_addr(dense_block_index);
    if(bank == 0)
    {
        return dense_count0[addr];
    }
    if(bank == 1)
    {
        return dense_count1[addr];
    }
    if(bank == 2)
    {
        return dense_count2[addr];
    }
    return dense_count3[addr];
}

static inline int coarse_addr(int hash, int slot)
{
#pragma HLS INLINE
    int local_hash = hash >> 1;
    return local_hash * BL_CAP + slot;
}

static inline Point get_coarse_point(
    Point* coarse_bl0,
    Point* coarse_bl1,
    int hash,
    int slot)
{
#pragma HLS INLINE
    int bank = hash & 1;
    int addr = coarse_addr(hash, slot);
    if(bank == 0)
    {
        return coarse_bl0[addr];
    }
    return coarse_bl1[addr];
}

static inline int dense_addr(
    int dense_base,
    int fine_code,
    int slot)
{
#pragma HLS INLINE
    int local_fine = fine_code >> 2;
    int local_block = dense_base * FINE_PER_BANK + local_fine;
    return local_block * BL_CAP + slot;
}

static inline Point get_dense_point(
    Point* dense_bl0,
    Point* dense_bl1,
    Point* dense_bl2,
    Point* dense_bl3,
    int dense_base,
    int fine_code,
    int slot)
{
#pragma HLS INLINE
    int bank = fine_code & 3;
    int addr = dense_addr(dense_base, fine_code, slot);
    if(bank == 0)
    {
        return dense_bl0[addr];
    }
    if(bank == 1)
    {
        return dense_bl1[addr];
    }
    if(bank == 2)
    {
        return dense_bl2[addr];
    }
    return dense_bl3[addr];
}

Dist cal_dist_hw(FixPt data1, FixPt data2) //data1是查询点，data2是参考点
{
#pragma HLS INLINE
    if(data2.x == Fix(500.0f))
    {
        return Dist(511.0f);
    }

    Fix dx = data1.x - data2.x;
    Fix dy = data1.y - data2.y;
    Fix dz = data1.z - data2.z;

    Dist dx2;
    Dist dy2;
    Dist dz2;
#pragma HLS bind_op variable=dx2 op=mul impl=dsp latency=2
#pragma HLS bind_op variable=dy2 op=mul impl=dsp latency=2
#pragma HLS bind_op variable=dz2 op=mul impl=dsp latency=2
    dx2 = dx * dx;
    dy2 = dy * dy;
    dz2 = dz * dz;

    Dist dist_xy = dx2 + dy2;
    Dist dist = dist_xy + dz2;
    return dist;
}

void input_query_hw(Point* set, hls::stream<Point>& set_input, int set_size)
{
    for(int i = 0; i < set_size; i++)
    {
#pragma HLS pipeline II=1

        Point temp_point = set[i];
        set_input.write(temp_point);
    }
}

void hash_query(
    hls::stream<Point>& set_input,
    hls::stream<Point>& map_q_fifo,
    hls::stream<voxel_int>& data_set_hash,
    hls::stream<FineCodeT>& fine_fifo,
    int set_size,
    Fix xmin,
    Fix ymin,
    Fix zmin,
    Fix unit_hw,
    voxel_int nx,
    voxel_int ny,
    voxel_int nz,
    voxel_int grid_count)
{
    for (int i = 0; i < set_size; i++) 
    {
#pragma HLS LOOP_TRIPCOUNT max=QUERY_MAX min=QUERY_MAX
#pragma HLS pipeline II=1
        Point raw_point = set_input.read();
        FixPt temp_point;
        temp_point.x = raw_point.x;
        temp_point.y = raw_point.y;
        temp_point.z = raw_point.z;
        map_q_fifo.write(raw_point);

        Fix data_x = temp_point.x;
        Fix data_y = temp_point.y;
        Fix data_z = temp_point.z;
        voxel_int x_dim = nx;
        voxel_int y_dim = ny;
        voxel_int z_dim = nz;

        voxel_int x_index;
        voxel_int y_index;
        voxel_int z_index;

        if (data_x <= xmin)
            x_index = 0;
        else
            x_index = (voxel_int)((data_x - xmin) / unit_hw);

        if (x_index >= x_dim)
            x_index = x_dim - 1;

        if (data_y <= ymin)
            y_index = 0;
        else
            y_index = (voxel_int)((data_y - ymin) / unit_hw);

        if (y_index >= y_dim)
            y_index = y_dim - 1;

        if (data_z <= zmin)
            z_index = 0;
        else
            z_index = (voxel_int)((data_z - zmin) / unit_hw);

        if (z_index >= z_dim)
            z_index = z_dim - 1;

        voxel_int data_hash = x_index * y_dim * z_dim + y_index * z_dim + z_index;

        if (data_hash >= grid_count)
            data_hash = (grid_count - 1);
        if (data_hash < 0)
            data_hash = 0;

        Fix cell_x = xmin + x_index * unit_hw;
        Fix cell_y = ymin + y_index * unit_hw;
        Fix cell_z = zmin + z_index * unit_hw;
        Fix depth1_split_unit = unit_hw / 2;
        Fix depth2_split_unit = unit_hw / 4;

        bool x_depth1 = (temp_point.x - cell_x) >= depth1_split_unit;
        bool y_depth1 = (temp_point.y - cell_y) >= depth1_split_unit;
        bool z_depth1 = (temp_point.z - cell_z) >= depth1_split_unit;
        Fix child_xmin = cell_x + (x_depth1 ? depth1_split_unit : Fix(0));
        Fix child_ymin = cell_y + (y_depth1 ? depth1_split_unit : Fix(0));
        Fix child_zmin = cell_z + (z_depth1 ? depth1_split_unit : Fix(0));
        bool x_depth2 = (temp_point.x - child_xmin) >= depth2_split_unit;
        bool y_depth2 = (temp_point.y - child_ymin) >= depth2_split_unit;
        bool z_depth2 = (temp_point.z - child_zmin) >= depth2_split_unit;

        FineCodeT fine_code = 0;
        fine_code[5] = x_depth1;
        fine_code[4] = y_depth1;
        fine_code[3] = z_depth1;
        fine_code[2] = x_depth2;
        fine_code[1] = y_depth2;
        fine_code[0] = z_depth2;
        
        data_set_hash.write(data_hash);
        fine_fifo.write(fine_code);
    }
}

void knn(
    FixPt* result,
    hls::stream<FixPt>& cand_fifo,
    hls::stream<bool>& update_flag_stream,
    hls::stream<Point>& knn_q_fifo,
    int q_set_size, hls::stream<Point>& append_points, int& append_count, bool allow_append)
{
    Dist distance[CAND_MAX];
    SortIdx index[CAND_MAX];
    static_assert(CAND_MAX == 64 && BL_CAP == 64, "Sorting indices require 64 candidates.");
    FixPt candidate_buffer[CAND_MAX];
    int selected_count = 0;

#pragma HLS bind_storage variable=distance type=ram_2p impl=bram
#pragma HLS bind_storage variable=index type=ram_2p impl=bram

    for(int i = 0; i < q_set_size; i++)
    {
#pragma HLS PIPELINE II=64
        Point raw_query = knn_q_fifo.read();
        FixPt q_temp_point;
        q_temp_point.x = raw_query.x;
        q_temp_point.y = raw_query.y;
        q_temp_point.z = raw_query.z;
        bool update_flag = update_flag_stream.read();

        if(update_flag)
        {
            for(int j = 0; j < BL_CAP; j++)
            {
#pragma HLS PIPELINE II=1
                candidate_buffer[j] = cand_fifo.read();
                distance[j] = cal_dist_hw(q_temp_point, candidate_buffer[j]);
                index[j] = j;
            }
        }
        else
        {
            for(int j = 0; j < BL_CAP; j++)
            {
#pragma HLS PIPELINE II=1
                distance[j] = cal_dist_hw(q_temp_point, candidate_buffer[j]);
                index[j] = j;
            }
        }
        sort64(distance, index);

        Dist candidate_res0 = distance[0];
        Dist candidate_res1 = distance[CAND_MAX-1];
        SortIdx nearest_index = (candidate_res0 < candidate_res1) ? index[0] : index[CAND_MAX-1];
        result[i] = candidate_buffer[nearest_index];
        Dist nearest_squared = (candidate_res0 < candidate_res1) ? candidate_res0 : candidate_res1;
        if (allow_append && nearest_squared > Dist(0.01f)) {
            append_points.write(raw_query);
            ++selected_count;
        }


    }
    append_count = selected_count;
}

static inline FixPt to_fix(Point point)
{
#pragma HLS INLINE
    FixPt point_hw;
    point_hw.x = point.x;
    point_hw.y = point.y;
    point_hw.z = point.z;
    return point_hw;
}

void get_candidates(
    hls::stream<voxel_int>& q_hash_stream,
    hls::stream<FineCodeT>& fine_fifo,
    hls::stream<Point>& map_q_fifo,
    hls::stream<FixPt>& cand_fifo,
    hls::stream<Point>& knn_q_fifo,
    hls::stream<bool>& update_flag_stream,
    Point* coarse_bl0,
    Point* coarse_bl1,
    Point* dense_bl0,
    Point* dense_bl1,
    Point* dense_bl2,
    Point* dense_bl3,
    HashStateT* hash_state0,
    HashStateT* hash_state1,
    BlCountT* dense_count0,
    BlCountT* dense_count1,
    BlCountT* dense_count2,
    BlCountT* dense_count3,
    voxel_int grid_count,
    int q_set_size)
{
    static_assert(DENSE_COST == 1, "Dense loop bounds require unit scan cost.");
    int previous_candidate_key = -1;

candidate_loop:
    for(int i = 0; i < q_set_size; i++)
    {
#pragma HLS LOOP_TRIPCOUNT max=QUERY_MAX min=1
        int q_hash = q_hash_stream.read();
        FineCodeT fine_code = fine_fifo.read();
        Point q_point = map_q_fifo.read();
        int q_hash_state = get_hash_state(
            hash_state0,
            hash_state1,
            q_hash);
        int dense_base = q_hash_state >= DENSE_TAG ?
            q_hash_state - DENSE_TAG : -1;
        int candidate_key = q_hash;
        if(dense_base >= 0)
        {
            candidate_key = grid_count + dense_base * FINE_BL_COUNT + fine_code;
        }

        bool update_flag = (i == 0 || candidate_key != previous_candidate_key);

        if(update_flag)
        {
            Point fallback_point;
            fallback_point.x = 500.0f;
            fallback_point.y = 500.0f;
            fallback_point.z = 500.0f;
            int emitted_count = 0;
            int scan_budget = 0;

            if(dense_base >= 0)
            {
                int scan_dense_base = dense_base;
                int dense_scan_limit = SCAN_BUDGET;
                if(dense_scan_limit > FINE_BL_COUNT)
                {
                    dense_scan_limit = FINE_BL_COUNT;
                }

            local_dense_loop:
                for(int fine_scan = 0; fine_scan < dense_scan_limit; fine_scan++)
                {
#pragma HLS LOOP_TRIPCOUNT max=SCAN_BUDGET min=0
                    if(emitted_count < BL_CAP)
                    {
                        scan_budget += DENSE_COST;
                        int dense_forward_count = FINE_BL_COUNT - fine_code;
                        int scan_fine_code = fine_code + fine_scan;
                        if(fine_scan >= dense_forward_count)
                        {
                            scan_fine_code =
                                fine_code - 1 - (fine_scan - dense_forward_count);
                        }

                        int dense_block_index =
                            scan_dense_base * FINE_BL_COUNT + scan_fine_code;
                        int dense_count = get_dense_count(
                            dense_count0,
                            dense_count1,
                            dense_count2,
                            dense_count3,
                            dense_block_index);

                        int dense_read_count = dense_count;
                        int dense_room_count = BL_CAP - emitted_count;
                        if(dense_read_count > dense_room_count)
                        {
                            dense_read_count = dense_room_count;
                        }
                        if(dense_read_count > BL_CAP)
                        {
                            dense_read_count = BL_CAP;
                        }

                    read_local_dense:
                        for(int j = 0; j < dense_read_count; j++)
                        {
#pragma HLS PIPELINE II=1
                            Point temp_point = get_dense_point(
                                dense_bl0,
                                dense_bl1,
                                dense_bl2,
                                dense_bl3,
                                scan_dense_base,
                                scan_fine_code,
                                j);
                            cand_fifo.write(to_fix(temp_point));
                            emitted_count++;
                        }
                    }
                }
            }
            else
            {

        read_bl_loop:
            for(int block_scan = 0; block_scan < SCAN_BL_MAX; block_scan++)
            {
#pragma HLS LOOP_TRIPCOUNT max=SCAN_BL_MAX min=0
                if(emitted_count < BL_CAP &&
                   scan_budget < SCAN_BUDGET)
                {
                    int scan_hash = q_hash + block_scan;
                    if(scan_hash >= grid_count)
                    {
                        break;
                    }
                    int scan_hash_state = get_hash_state(
                        hash_state0,
                        hash_state1,
                        scan_hash);

                    if(scan_hash_state >= DENSE_TAG)
                    {
                        int scan_dense_base = scan_hash_state - DENSE_TAG;
                        int dense_scan_limit =
                            SCAN_BUDGET - scan_budget;
                        if(dense_scan_limit > FINE_BL_COUNT)
                        {
                            dense_scan_limit = FINE_BL_COUNT;
                        }

                    scan_dense_loop:
                        for(int fine_scan = 0; fine_scan < dense_scan_limit; fine_scan++)
                        {
#pragma HLS LOOP_TRIPCOUNT max=SCAN_BUDGET min=0
                            if(emitted_count < BL_CAP)
                            {
                                scan_budget += DENSE_COST;
                                int scan_fine_code = fine_scan;

                                int dense_block_index = scan_dense_base * FINE_BL_COUNT + scan_fine_code;
                                int dense_count = get_dense_count(
                                    dense_count0,
                                    dense_count1,
                                    dense_count2,
                                    dense_count3,
                                    dense_block_index);

                                int dense_read_count = dense_count;
                                int dense_room_count = BL_CAP - emitted_count;
                                if(dense_read_count > dense_room_count)
                                {
                                    dense_read_count = dense_room_count;
                                }
                                if(dense_read_count > BL_CAP)
                                {
                                    dense_read_count = BL_CAP;
                                }

                            read_scan_dense:
                                for(int j = 0; j < dense_read_count; j++)
                                {
#pragma HLS PIPELINE II=1
                                    Point temp_point = get_dense_point(
                                        dense_bl0,
                                        dense_bl1,
                                        dense_bl2,
                                        dense_bl3,
                                        scan_dense_base,
                                        scan_fine_code,
                                        j);
                                    cand_fifo.write(to_fix(temp_point));
                                    emitted_count++;
                                }
                            }
                        }
                    }
                    else
                    {
                        {
                            scan_budget += COARSE_COST;
                            int coarse_count = scan_hash_state;
                            int coarse_read_count = coarse_count;
                            int coarse_room_count = BL_CAP - emitted_count;
                            if(coarse_read_count > coarse_room_count)
                            {
                                coarse_read_count = coarse_room_count;
                            }
                            if(coarse_read_count > BL_CAP)
                            {
                                coarse_read_count = BL_CAP;
                            }

                        read_scan_coarse:
                            for(int j = 0; j < coarse_read_count; j++)
                            {
#pragma HLS PIPELINE II=1
                                Point temp_point = get_coarse_point(
                                    coarse_bl0,
                                    coarse_bl1,
                                    scan_hash,
                                    j);
                                cand_fifo.write(to_fix(temp_point));
                                emitted_count++;
                            }
                        }
                    }
                }
            }
            }

            int fill_count = BL_CAP - emitted_count;
        pad_candidates:
            for(int j = 0; j < fill_count; j++)
            {
#pragma HLS PIPELINE II=1
                cand_fifo.write(to_fix(fallback_point));
            }
        }

        knn_q_fifo.write(q_point);
        update_flag_stream.write(update_flag);
        previous_candidate_key = candidate_key;
    }
}

void search_bl(FixPt* result_hw, Point* query_set,
    Point* coarse_bl0, Point* coarse_bl1,
    Point* dense_bl0, Point* dense_bl1,
    Point* dense_bl2, Point* dense_bl3,
    HashStateT* hash_state0, HashStateT* hash_state1,
    BlCountT* dense_count0, BlCountT* dense_count1,
    BlCountT* dense_count2, BlCountT* dense_count3,
    int q_set_size,
    Fix xmin, Fix ymin, Fix zmin, Fix grid_unit,
    voxel_int nx, voxel_int ny, voxel_int nz, voxel_int grid_count, hls::stream<Point>& append_points, int& append_count, bool allow_append)
{
    hls::stream<Point> q_set_stream;
    hls::stream<Point> map_q_fifo;
    hls::stream<FixPt> cand_fifo;
    hls::stream<Point> knn_q_fifo;
    hls::stream<voxel_int> q_hash_stream;
    hls::stream<FineCodeT> fine_fifo;
    hls::stream<bool> update_flag_stream;

    #pragma HLS STREAM variable=q_set_stream depth=IN_FIFO_DEPTH
    #pragma HLS STREAM variable=map_q_fifo depth=HASH_FIFO_DEPTH
    #pragma HLS STREAM variable=cand_fifo depth=CAND_FIFO_DEPTH
    #pragma HLS STREAM variable=knn_q_fifo depth=KNN_FIFO_DEPTH
    #pragma HLS STREAM variable=q_hash_stream depth=HASH_FIFO_DEPTH
    #pragma HLS STREAM variable=fine_fifo depth=HASH_FIFO_DEPTH
    #pragma HLS STREAM variable=update_flag_stream depth=FLAG_FIFO_DEPTH

    #pragma HLS DATAFLOW

    input_query_hw(query_set, q_set_stream, q_set_size);
    hash_query(
        q_set_stream,
        map_q_fifo,
        q_hash_stream,
        fine_fifo,
        q_set_size,
        xmin,
        ymin,
        zmin,
        grid_unit,
        nx,
        ny,
        nz,
        grid_count);
    get_candidates(
        q_hash_stream,
        fine_fifo,
        map_q_fifo,
        cand_fifo,
        knn_q_fifo,
        update_flag_stream,
        coarse_bl0,
        coarse_bl1,
        dense_bl0,
        dense_bl1,
        dense_bl2,
        dense_bl3,
        hash_state0,
        hash_state1,
        dense_count0,
        dense_count1,
        dense_count2,
        dense_count3,
        grid_count,
        q_set_size);
    knn(result_hw, cand_fifo, update_flag_stream, knn_q_fifo, q_set_size, append_points, append_count, allow_append);
}

void compareSwap(Dist &a, Dist &b, SortIdx &a_index, SortIdx &b_index, bool dir) {
    #pragma HLS INLINE
    if (dir == (a > b)) {
        Dist tmp = a;
        a = b;
        b = tmp;

        SortIdx tmp_index = a_index;
        a_index = b_index;
        b_index = tmp_index;
    }
}

void sort64(Dist* arr, SortIdx* arr_index) 
{
#pragma HLS INLINE
    for(int i = 0; i < 32; i++) {
#pragma HLS UNROLL
        compareSwap(arr[i*2], arr[i*2 + 1], arr_index[i*2], arr_index[i*2 + 1], i%2==0);
    }

    for(int j = 0; j < 16; j++) {
#pragma HLS UNROLL
        compareSwap(arr[j*4], arr[j*4 + 2], arr_index[j*4], arr_index[j*4 + 2], j%2==0);
        compareSwap(arr[j*4 + 1], arr[j*4 + 3], arr_index[j*4 + 1], arr_index[j*4 + 3], j%2==0);
    }
    for(int jj = 0; jj < 16; jj++) {
#pragma HLS UNROLL
        compareSwap(arr[jj*4], arr[jj*4 + 1], arr_index[jj*4], arr_index[jj*4 + 1], jj%2==0);
        compareSwap(arr[jj*4 + 2], arr[jj*4 + 3], arr_index[jj*4 + 2], arr_index[jj*4 + 3], jj%2==0);
    }

    for(int k = 0; k < 8; k++) {
#pragma HLS UNROLL
        compareSwap(arr[k*8], arr[k*8 + 4], arr_index[k*8], arr_index[k*8 + 4], k%2==0);
        compareSwap(arr[k*8 + 1], arr[k*8 + 5], arr_index[k*8 + 1], arr_index[k*8 + 5], k%2==0);
        compareSwap(arr[k*8 + 2], arr[k*8 + 6], arr_index[k*8 + 2], arr_index[k*8 + 6], k%2==0);
        compareSwap(arr[k*8 + 3], arr[k*8 + 7], arr_index[k*8 + 3], arr_index[k*8 + 7], k%2==0);
    }
    for(int kk = 0; kk < 8; kk++) {
#pragma HLS UNROLL
        compareSwap(arr[kk*8], arr[kk*8 + 2], arr_index[kk*8], arr_index[kk*8 + 2], kk%2==0);
        compareSwap(arr[kk*8 + 1], arr[kk*8 + 3], arr_index[kk*8 + 1], arr_index[kk*8 + 3], kk%2==0);
        compareSwap(arr[kk*8 + 4], arr[kk*8 + 6], arr_index[kk*8 + 4], arr_index[kk*8 + 6], kk%2==0);
        compareSwap(arr[kk*8 + 5], arr[kk*8 + 7], arr_index[kk*8 + 5], arr_index[kk*8 + 7], kk%2==0);
    }
    for(int kkk = 0; kkk < 8; kkk++) {
#pragma HLS UNROLL
        compareSwap(arr[kkk*8], arr[kkk*8 + 1], arr_index[kkk*8], arr_index[kkk*8 + 1], kkk%2==0);
        compareSwap(arr[kkk*8 + 2], arr[kkk*8 + 3], arr_index[kkk*8 + 2], arr_index[kkk*8 + 3], kkk%2==0);
        compareSwap(arr[kkk*8 + 4], arr[kkk*8 + 5], arr_index[kkk*8 + 4], arr_index[kkk*8 + 5], kkk%2==0);
        compareSwap(arr[kkk*8 + 6], arr[kkk*8 + 7], arr_index[kkk*8 + 6], arr_index[kkk*8 + 7], kkk%2==0);
    }

    for(int l = 0; l < 4; l++){
#pragma HLS UNROLL
        compareSwap(arr[l*16], arr[l*16 + 8], arr_index[l*16], arr_index[l*16 + 8], l%2==0);
        compareSwap(arr[l*16 + 1], arr[l*16 + 9], arr_index[l*16 + 1], arr_index[l*16 + 9], l%2==0);
        compareSwap(arr[l*16 + 2], arr[l*16 + 10], arr_index[l*16 + 2], arr_index[l*16 + 10], l%2==0);
        compareSwap(arr[l*16 + 3], arr[l*16 + 11], arr_index[l*16 + 3], arr_index[l*16 + 11], l%2==0);
        compareSwap(arr[l*16 + 4], arr[l*16 + 12], arr_index[l*16 + 4], arr_index[l*16 + 12], l%2==0);
        compareSwap(arr[l*16 + 5], arr[l*16 + 13], arr_index[l*16 + 5], arr_index[l*16 + 13], l%2==0);
        compareSwap(arr[l*16 + 6], arr[l*16 + 14], arr_index[l*16 + 6], arr_index[l*16 + 14], l%2==0);
        compareSwap(arr[l*16 + 7], arr[l*16 + 15], arr_index[l*16 + 7], arr_index[l*16 + 15], l%2==0);
    }

    for(int ll = 0; ll < 4; ll++){
#pragma HLS UNROLL
        compareSwap(arr[ll*16], arr[ll*16 + 4], arr_index[ll*16], arr_index[ll*16 + 4], ll%2==0);
        compareSwap(arr[ll*16 + 1], arr[ll*16 + 5], arr_index[ll*16 + 1], arr_index[ll*16 + 5], ll%2==0);
        compareSwap(arr[ll*16 + 2], arr[ll*16 + 6], arr_index[ll*16 + 2], arr_index[ll*16 + 6], ll%2==0);
        compareSwap(arr[ll*16 + 3], arr[ll*16 + 7], arr_index[ll*16 + 3], arr_index[ll*16 + 7], ll%2==0);
        compareSwap(arr[ll*16 + 8], arr[ll*16 + 12], arr_index[ll*16 + 8], arr_index[ll*16 + 12], ll%2==0);
        compareSwap(arr[ll*16 + 9], arr[ll*16 + 13], arr_index[ll*16 + 9], arr_index[ll*16 + 13], ll%2==0);
        compareSwap(arr[ll*16 + 10], arr[ll*16 + 14], arr_index[ll*16 + 10], arr_index[ll*16 + 14], ll%2==0);
        compareSwap(arr[ll*16 + 11], arr[ll*16 + 15], arr_index[ll*16 + 11], arr_index[ll*16 + 15], ll%2==0);
    }

    for (int lll = 0; lll < 4; lll++){
#pragma HLS UNROLL
        compareSwap(arr[lll*16], arr[lll*16 + 2], arr_index[lll*16], arr_index[lll*16 + 2], lll%2==0);
        compareSwap(arr[lll*16 + 1], arr[lll*16 + 3], arr_index[lll*16 + 1], arr_index[lll*16 + 3], lll%2==0);
        compareSwap(arr[lll*16 + 4], arr[lll*16 + 6], arr_index[lll*16 + 4], arr_index[lll*16 + 6], lll%2==0);
        compareSwap(arr[lll*16 + 5], arr[lll*16 + 7], arr_index[lll*16 + 5], arr_index[lll*16 + 7], lll%2==0);
        compareSwap(arr[lll*16 + 8], arr[lll*16 + 10], arr_index[lll*16 + 8], arr_index[lll*16 + 10], lll%2==0);
        compareSwap(arr[lll*16 + 9], arr[lll*16 + 11], arr_index[lll*16 + 9], arr_index[lll*16 + 11], lll%2==0);
        compareSwap(arr[lll*16 + 12], arr[lll*16 + 14], arr_index[lll*16 + 12], arr_index[lll*16 + 14], lll%2==0);
        compareSwap(arr[lll*16 + 13], arr[lll*16 + 15], arr_index[lll*16 + 13], arr_index[lll*16 + 15], lll%2==0);
    }

    for (int llll = 0; llll < 4; llll++){
#pragma HLS UNROLL
        compareSwap(arr[llll*16], arr[llll*16 + 1], arr_index[llll*16], arr_index[llll*16 + 1], llll%2==0);
        compareSwap(arr[llll*16 + 2], arr[llll*16 + 3], arr_index[llll*16 + 2], arr_index[llll*16 + 3], llll%2==0);
        compareSwap(arr[llll*16 + 4], arr[llll*16 + 5], arr_index[llll*16 + 4], arr_index[llll*16 + 5], llll%2==0);
        compareSwap(arr[llll*16 + 6], arr[llll*16 + 7], arr_index[llll*16 + 6], arr_index[llll*16 + 7], llll%2==0);
        compareSwap(arr[llll*16 + 8], arr[llll*16 + 9], arr_index[llll*16 + 8], arr_index[llll*16 + 9], llll%2==0);
        compareSwap(arr[llll*16 + 10], arr[llll*16 + 11], arr_index[llll*16 + 10], arr_index[llll*16 + 11], llll%2==0);
        compareSwap(arr[llll*16 + 12], arr[llll*16 + 13], arr_index[llll*16 + 12], arr_index[llll*16 + 13], llll%2==0);
        compareSwap(arr[llll*16 + 14], arr[llll*16 + 15], arr_index[llll*16 + 14], arr_index[llll*16 + 15], llll%2==0);
    }


    for(int m = 0; m < 2; m++){
#pragma HLS UNROLL
        compareSwap(arr[m*32], arr[m*32 + 16], arr_index[m*32], arr_index[m*32 + 16], m%2==0);
        compareSwap(arr[m*32 + 1], arr[m*32 + 17], arr_index[m*32 + 1], arr_index[m*32 + 17], m%2==0);
        compareSwap(arr[m*32 + 2], arr[m*32 + 18], arr_index[m*32 + 2], arr_index[m*32 + 18], m%2==0);
        compareSwap(arr[m*32 + 3], arr[m*32 + 19], arr_index[m*32 + 3], arr_index[m*32 + 19], m%2==0);
        compareSwap(arr[m*32 + 4], arr[m*32 + 20], arr_index[m*32 + 4], arr_index[m*32 + 20], m%2==0);
        compareSwap(arr[m*32 + 5], arr[m*32 + 21], arr_index[m*32 + 5], arr_index[m*32 + 21], m%2==0);
        compareSwap(arr[m*32 + 6], arr[m*32 + 22], arr_index[m*32 + 6], arr_index[m*32 + 22], m%2==0);
        compareSwap(arr[m*32 + 7], arr[m*32 + 23], arr_index[m*32 + 7], arr_index[m*32 + 23], m%2==0);
        compareSwap(arr[m*32 + 8], arr[m*32 + 24], arr_index[m*32 + 8], arr_index[m*32 + 24], m%2==0);
        compareSwap(arr[m*32 + 9], arr[m*32 + 25], arr_index[m*32 + 9], arr_index[m*32 + 25], m%2==0);
        compareSwap(arr[m*32 + 10], arr[m*32 + 26], arr_index[m*32 + 10], arr_index[m*32 + 26], m%2==0);
        compareSwap(arr[m*32 + 11], arr[m*32 + 27], arr_index[m*32 + 11], arr_index[m*32 + 27], m%2==0);
        compareSwap(arr[m*32 + 12], arr[m*32 + 28], arr_index[m*32 + 12], arr_index[m*32 + 28], m%2==0);
        compareSwap(arr[m*32 + 13], arr[m*32 + 29], arr_index[m*32 + 13], arr_index[m*32 + 29], m%2==0);
        compareSwap(arr[m*32 + 14], arr[m*32 + 30], arr_index[m*32 + 14], arr_index[m*32 + 30], m%2==0);
        compareSwap(arr[m*32 + 15], arr[m*32 + 31], arr_index[m*32 + 15], arr_index[m*32 + 31], m%2==0);
    }

    for(int mm = 0; mm < 2; mm++){
#pragma HLS UNROLL
        compareSwap(arr[mm*32], arr[mm*32 + 8], arr_index[mm*32], arr_index[mm*32 + 8], mm%2==0);
        compareSwap(arr[mm*32 + 1], arr[mm*32 + 9], arr_index[mm*32 + 1], arr_index[mm*32 + 9], mm%2==0);
        compareSwap(arr[mm*32 + 2], arr[mm*32 + 10], arr_index[mm*32 + 2], arr_index[mm*32 + 10], mm%2==0);
        compareSwap(arr[mm*32 + 3], arr[mm*32 + 11], arr_index[mm*32 + 3], arr_index[mm*32 + 11], mm%2==0);
        compareSwap(arr[mm*32 + 4], arr[mm*32 + 12], arr_index[mm*32 + 4], arr_index[mm*32 + 12], mm%2==0);
        compareSwap(arr[mm*32 + 5], arr[mm*32 + 13], arr_index[mm*32 + 5], arr_index[mm*32 + 13], mm%2==0);
        compareSwap(arr[mm*32 + 6], arr[mm*32 + 14], arr_index[mm*32 + 6], arr_index[mm*32 + 14], mm%2==0);
        compareSwap(arr[mm*32 + 7], arr[mm*32 + 15], arr_index[mm*32 + 7], arr_index[mm*32 + 15], mm%2==0);
        compareSwap(arr[mm*32 + 16], arr[mm*32 + 24], arr_index[mm*32 + 16], arr_index[mm*32 + 24], mm%2==0);
        compareSwap(arr[mm*32 + 17], arr[mm*32 + 25], arr_index[mm*32 + 17], arr_index[mm*32 + 25], mm%2==0);
        compareSwap(arr[mm*32 + 18], arr[mm*32 + 26], arr_index[mm*32 + 18], arr_index[mm*32 + 26], mm%2==0);
        compareSwap(arr[mm*32 + 19], arr[mm*32 + 27], arr_index[mm*32 + 19], arr_index[mm*32 + 27], mm%2==0);
        compareSwap(arr[mm*32 + 20], arr[mm*32 + 28], arr_index[mm*32 + 20], arr_index[mm*32 + 28], mm%2==0);
        compareSwap(arr[mm*32 + 21], arr[mm*32 + 29], arr_index[mm*32 + 21], arr_index[mm*32 + 29], mm%2==0);
        compareSwap(arr[mm*32 + 22], arr[mm*32 + 30], arr_index[mm*32 + 22], arr_index[mm*32 + 30], mm%2==0);
        compareSwap(arr[mm*32 + 23], arr[mm*32 + 31], arr_index[mm*32 + 23], arr_index[mm*32 + 31], mm%2==0);
    }

    for(int mmm = 0; mmm < 2; mmm++){
#pragma HLS UNROLL
        compareSwap(arr[mmm*32], arr[mmm*32 + 4], arr_index[mmm*32], arr_index[mmm*32 + 4], mmm%2==0);
        compareSwap(arr[mmm*32 + 1], arr[mmm*32 + 5], arr_index[mmm*32 + 1], arr_index[mmm*32 + 5], mmm%2==0);
        compareSwap(arr[mmm*32 + 2], arr[mmm*32 + 6], arr_index[mmm*32 + 2], arr_index[mmm*32 + 6], mmm%2==0);
        compareSwap(arr[mmm*32 + 3], arr[mmm*32 + 7], arr_index[mmm*32 + 3], arr_index[mmm*32 + 7], mmm%2==0);
        compareSwap(arr[mmm*32 + 8], arr[mmm*32 + 12], arr_index[mmm*32 + 8], arr_index[mmm*32 + 12], mmm%2==0);
        compareSwap(arr[mmm*32 + 9], arr[mmm*32 + 13], arr_index[mmm*32 + 9], arr_index[mmm*32 + 13], mmm%2==0);
        compareSwap(arr[mmm*32 + 10], arr[mmm*32 + 14], arr_index[mmm*32 + 10], arr_index[mmm*32 + 14], mmm%2==0);
        compareSwap(arr[mmm*32 + 11], arr[mmm*32 + 15], arr_index[mmm*32 + 11], arr_index[mmm*32 + 15], mmm%2==0);
        compareSwap(arr[mmm*32 + 16], arr[mmm*32 + 20], arr_index[mmm*32 + 16], arr_index[mmm*32 + 20], mmm%2==0);
        compareSwap(arr[mmm*32 + 17], arr[mmm*32 + 21], arr_index[mmm*32 + 17], arr_index[mmm*32 + 21], mmm%2==0);
        compareSwap(arr[mmm*32 + 18], arr[mmm*32 + 22], arr_index[mmm*32 + 18], arr_index[mmm*32 + 22], mmm%2==0);
        compareSwap(arr[mmm*32 + 19], arr[mmm*32 + 23], arr_index[mmm*32 + 19], arr_index[mmm*32 + 23], mmm%2==0);
        compareSwap(arr[mmm*32 + 24], arr[mmm*32 + 28], arr_index[mmm*32 + 24], arr_index[mmm*32 + 28], mmm%2==0);
        compareSwap(arr[mmm*32 + 25], arr[mmm*32 + 29], arr_index[mmm*32 + 25], arr_index[mmm*32 + 29], mmm%2==0);
        compareSwap(arr[mmm*32 + 26], arr[mmm*32 + 30], arr_index[mmm*32 + 26], arr_index[mmm*32 + 30], mmm%2==0);
        compareSwap(arr[mmm*32 + 27], arr[mmm*32 + 31], arr_index[mmm*32 + 27], arr_index[mmm*32 + 31], mmm%2==0);
    }

    for(int mmmm = 0; mmmm < 2; mmmm ++){
#pragma HLS UNROLL
        compareSwap(arr[mmmm*32], arr[mmmm*32 + 2], arr_index[mmmm*32], arr_index[mmmm*32 + 2], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 1], arr[mmmm*32 + 3], arr_index[mmmm*32 + 1], arr_index[mmmm*32 + 3], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 4], arr[mmmm*32 + 6], arr_index[mmmm*32 + 4], arr_index[mmmm*32 + 6], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 5], arr[mmmm*32 + 7], arr_index[mmmm*32 + 5], arr_index[mmmm*32 + 7], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 8], arr[mmmm*32 + 10], arr_index[mmmm*32 + 8], arr_index[mmmm*32 + 10], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 9], arr[mmmm*32 + 11], arr_index[mmmm*32 + 9], arr_index[mmmm*32 + 11], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 12], arr[mmmm*32 + 14], arr_index[mmmm*32 + 12], arr_index[mmmm*32 + 14], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 13], arr[mmmm*32 + 15], arr_index[mmmm*32 + 13], arr_index[mmmm*32 + 15], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 16], arr[mmmm*32 + 18], arr_index[mmmm*32 + 16], arr_index[mmmm*32 + 18], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 17], arr[mmmm*32 + 19], arr_index[mmmm*32 + 17], arr_index[mmmm*32 + 19], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 20], arr[mmmm*32 + 22], arr_index[mmmm*32 + 20], arr_index[mmmm*32 + 22], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 21], arr[mmmm*32 + 23], arr_index[mmmm*32 + 21], arr_index[mmmm*32 + 23], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 24], arr[mmmm*32 + 26], arr_index[mmmm*32 + 24], arr_index[mmmm*32 + 26], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 25], arr[mmmm*32 + 27], arr_index[mmmm*32 + 25], arr_index[mmmm*32 + 27], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 28], arr[mmmm*32 + 30], arr_index[mmmm*32 + 28], arr_index[mmmm*32 + 30], mmmm%2==0);
        compareSwap(arr[mmmm*32 + 29], arr[mmmm*32 + 31], arr_index[mmmm*32 + 29], arr_index[mmmm*32 + 31], mmmm%2==0);
    }

    for(int m5 = 0; m5 < 2; m5++){
#pragma HLS UNROLL
        compareSwap(arr[m5*32], arr[m5*32 + 1], arr_index[m5*32], arr_index[m5*32 + 1], m5%2==0);
        compareSwap(arr[m5*32 + 2], arr[m5*32 + 3], arr_index[m5*32 + 2], arr_index[m5*32 + 3], m5%2==0);
        compareSwap(arr[m5*32 + 4], arr[m5*32 + 5], arr_index[m5*32 + 4], arr_index[m5*32 + 5], m5%2==0);
        compareSwap(arr[m5*32 + 6], arr[m5*32 + 7], arr_index[m5*32 + 6], arr_index[m5*32 + 7], m5%2==0);
        compareSwap(arr[m5*32 + 8], arr[m5*32 + 9], arr_index[m5*32 + 8], arr_index[m5*32 + 9], m5%2==0);
        compareSwap(arr[m5*32 + 10], arr[m5*32 + 11], arr_index[m5*32 + 10], arr_index[m5*32 + 11], m5%2==0);
        compareSwap(arr[m5*32 + 12], arr[m5*32 + 13], arr_index[m5*32 + 12], arr_index[m5*32 + 13], m5%2==0);
        compareSwap(arr[m5*32 + 14], arr[m5*32 + 15], arr_index[m5*32 + 14], arr_index[m5*32 + 15], m5%2==0);
        compareSwap(arr[m5*32 + 16], arr[m5*32 + 17], arr_index[m5*32 + 16], arr_index[m5*32 + 17], m5%2==0);
        compareSwap(arr[m5*32 + 18], arr[m5*32 + 19], arr_index[m5*32 + 18], arr_index[m5*32 + 19], m5%2==0);
        compareSwap(arr[m5*32 + 20], arr[m5*32 + 21], arr_index[m5*32 + 20], arr_index[m5*32 + 21], m5%2==0);
        compareSwap(arr[m5*32 + 22], arr[m5*32 + 23], arr_index[m5*32 + 22], arr_index[m5*32 + 23], m5%2==0);
        compareSwap(arr[m5*32 + 24], arr[m5*32 + 25], arr_index[m5*32 + 24], arr_index[m5*32 + 25], m5%2==0);
        compareSwap(arr[m5*32 + 26], arr[m5*32 + 27], arr_index[m5*32 + 26], arr_index[m5*32 + 27], m5%2==0);
        compareSwap(arr[m5*32 + 28], arr[m5*32 + 29], arr_index[m5*32 + 28], arr_index[m5*32 + 29], m5%2==0);
        compareSwap(arr[m5*32 + 30], arr[m5*32 + 31], arr_index[m5*32 + 30], arr_index[m5*32 + 31], m5%2==0);
    }

    //Stage 6

//     for(int n = 0; n < 1; n++){
// #pragma HLS UNROLL
//         compareSwap(arr[n*64], arr[n*64 + 32], arr_index[n*64], arr_index[n*64 + 32], n%2==0);
//         compareSwap(arr[n*64 + 1], arr[n*64 + 33], arr_index[n*64 + 1], arr_index[n*64 + 33], n%2==0);
//         compareSwap(arr[n*64 + 2], arr[n*64 + 34], arr_index[n*64 + 2], arr_index[n*64 + 34], n%2==0);
//         compareSwap(arr[n*64 + 3], arr[n*64 + 35], arr_index[n*64 + 3], arr_index[n*64 + 35], n%2==0);
//         compareSwap(arr[n*64 + 4], arr[n*64 + 36], arr_index[n*64 + 4], arr_index[n*64 + 36], n%2==0);
//         compareSwap(arr[n*64 + 5], arr[n*64 + 37], arr_index[n*64 + 5], arr_index[n*64 + 37], n%2==0);
//         compareSwap(arr[n*64 + 6], arr[n*64 + 38], arr_index[n*64 + 6], arr_index[n*64 + 38], n%2==0);
//         compareSwap(arr[n*64 + 7], arr[n*64 + 39], arr_index[n*64 + 7], arr_index[n*64 + 39], n%2==0);
//         compareSwap(arr[n*64 + 8], arr[n*64 + 40], arr_index[n*64 + 8], arr_index[n*64 + 40], n%2==0);
//         compareSwap(arr[n*64 + 9], arr[n*64 + 41], arr_index[n*64 + 9], arr_index[n*64 + 41], n%2==0);
//         compareSwap(arr[n*64 + 10], arr[n*64 + 42], arr_index[n*64 + 10], arr_index[n*64 + 42], n%2==0);
//         compareSwap(arr[n*64 + 11], arr[n*64 + 43], arr_index[n*64 + 11], arr_index[n*64 + 43], n%2==0);
//         compareSwap(arr[n*64 + 12], arr[n*64 + 44], arr_index[n*64 + 12], arr_index[n*64 + 44], n%2==0);
//         compareSwap(arr[n*64 + 13], arr[n*64 + 45], arr_index[n*64 + 13], arr_index[n*64 + 45], n%2==0);
//         compareSwap(arr[n*64 + 14], arr[n*64 + 46], arr_index[n*64 + 14], arr_index[n*64 + 46], n%2==0);
//         compareSwap(arr[n*64 + 15], arr[n*64 + 47], arr_index[n*64 + 15], arr_index[n*64 + 47], n%2==0);
//         compareSwap(arr[n*64 + 16], arr[n*64 + 48], arr_index[n*64 + 16], arr_index[n*64 + 48], n%2==0);
//         compareSwap(arr[n*64 + 17], arr[n*64 + 49], arr_index[n*64 + 17], arr_index[n*64 + 49], n%2==0);
//         compareSwap(arr[n*64 + 18], arr[n*64 + 50], arr_index[n*64 + 18], arr_index[n*64 + 50], n%2==0);
//         compareSwap(arr[n*64 + 19], arr[n*64 + 51], arr_index[n*64 + 19], arr_index[n*64 + 51], n%2==0);
//         compareSwap(arr[n*64 + 20], arr[n*64 + 52], arr_index[n*64 + 20], arr_index[n*64 + 52], n%2==0);
//         compareSwap(arr[n*64 + 21], arr[n*64 + 53], arr_index[n*64 + 21], arr_index[n*64 + 53], n%2==0);
//         compareSwap(arr[n*64 + 22], arr[n*64 + 54], arr_index[n*64 + 22], arr_index[n*64 + 54], n%2==0);
//         compareSwap(arr[n*64 + 23], arr[n*64 + 55], arr_index[n*64 + 23], arr_index[n*64 + 55], n%2==0);
//         compareSwap(arr[n*64 + 24], arr[n*64 + 56], arr_index[n*64 + 24], arr_index[n*64 + 56], n%2==0);
//         compareSwap(arr[n*64 + 25], arr[n*64 + 57], arr_index[n*64 + 25], arr_index[n*64 + 57], n%2==0);
//         compareSwap(arr[n*64 + 26], arr[n*64 + 58], arr_index[n*64 + 26], arr_index[n*64 + 58], n%2==0);
//         compareSwap(arr[n*64 + 27], arr[n*64 + 59], arr_index[n*64 + 27], arr_index[n*64 + 59], n%2==0);
//         compareSwap(arr[n*64 + 28], arr[n*64 + 60], arr_index[n*64 + 28], arr_index[n*64 + 60], n%2==0);
//         compareSwap(arr[n*64 + 29], arr[n*64 + 61], arr_index[n*64 + 29], arr_index[n*64 + 61], n%2==0);
//         compareSwap(arr[n*64 + 30], arr[n*64 + 62], arr_index[n*64 + 30], arr_index[n*64 + 62], n%2==0);
//         compareSwap(arr[n*64 + 31], arr[n*64 + 63], arr_index[n*64 + 31], arr_index[n*64 + 63], n%2==0);
//     }

//     for(int n2 = 0; n2 < 1; n2++){
// #pragma HLS UNROLL
//         compareSwap(arr[n2*64], arr[n2*64 + 16], arr_index[n2*64], arr_index[n2*64 + 16], n2%2==0);
//         compareSwap(arr[n2*64 + 1], arr[n2*64 + 17], arr_index[n2*64 + 1], arr_index[n2*64 + 17], n2%2==0);
//         compareSwap(arr[n2*64 + 2], arr[n2*64 + 18], arr_index[n2*64 + 2], arr_index[n2*64 + 18], n2%2==0);
//         compareSwap(arr[n2*64 + 3], arr[n2*64 + 19], arr_index[n2*64 + 3], arr_index[n2*64 + 19], n2%2==0);
//         compareSwap(arr[n2*64 + 4], arr[n2*64 + 20], arr_index[n2*64 + 4], arr_index[n2*64 + 20], n2%2==0);
//         compareSwap(arr[n2*64 + 5], arr[n2*64 + 21], arr_index[n2*64 + 5], arr_index[n2*64 + 21], n2%2==0);
//         compareSwap(arr[n2*64 + 6], arr[n2*64 + 22], arr_index[n2*64 + 6], arr_index[n2*64 + 22], n2%2==0);
//         compareSwap(arr[n2*64 + 7], arr[n2*64 + 23], arr_index[n2*64 + 7], arr_index[n2*64 + 23], n2%2==0);
//         compareSwap(arr[n2*64 + 8], arr[n2*64 + 24], arr_index[n2*64 + 8], arr_index[n2*64 + 24], n2%2==0);
//         compareSwap(arr[n2*64 + 9], arr[n2*64 + 25], arr_index[n2*64 + 9], arr_index[n2*64 + 25], n2%2==0);
//         compareSwap(arr[n2*64 + 10], arr[n2*64 + 26], arr_index[n2*64 + 10], arr_index[n2*64 + 26], n2%2==0);
//         compareSwap(arr[n2*64 + 11], arr[n2*64 + 27], arr_index[n2*64 + 11], arr_index[n2*64 + 27], n2%2==0);
//         compareSwap(arr[n2*64 + 12], arr[n2*64 + 28], arr_index[n2*64 + 12], arr_index[n2*64 + 28], n2%2==0);
//         compareSwap(arr[n2*64 + 13], arr[n2*64 + 29], arr_index[n2*64 + 13], arr_index[n2*64 + 29], n2%2==0);
//         compareSwap(arr[n2*64 + 14], arr[n2*64 + 30], arr_index[n2*64 + 14], arr_index[n2*64 + 30], n2%2==0);
//         compareSwap(arr[n2*64 + 15], arr[n2*64 + 31], arr_index[n2*64 + 15], arr_index[n2*64 + 31], n2%2==0);
        
//         compareSwap(arr[n2*64 + 32], arr[n2*64 + 48], arr_index[n2*64 + 32], arr_index[n2*64 + 48], n2%2==0);
//         compareSwap(arr[n2*64 + 33], arr[n2*64 + 49], arr_index[n2*64 + 33], arr_index[n2*64 + 49], n2%2==0);
//         compareSwap(arr[n2*64 + 34], arr[n2*64 + 50], arr_index[n2*64 + 34], arr_index[n2*64 + 50], n2%2==0);
//         compareSwap(arr[n2*64 + 35], arr[n2*64 + 51], arr_index[n2*64 + 35], arr_index[n2*64 + 51], n2%2==0);
//         compareSwap(arr[n2*64 + 36], arr[n2*64 + 52], arr_index[n2*64 + 36], arr_index[n2*64 + 52], n2%2==0);
//         compareSwap(arr[n2*64 + 37], arr[n2*64 + 53], arr_index[n2*64 + 37], arr_index[n2*64 + 53], n2%2==0);
//         compareSwap(arr[n2*64 + 38], arr[n2*64 + 54], arr_index[n2*64 + 38], arr_index[n2*64 + 54], n2%2==0);
//         compareSwap(arr[n2*64 + 39], arr[n2*64 + 55], arr_index[n2*64 + 39], arr_index[n2*64 + 55], n2%2==0);
//         compareSwap(arr[n2*64 + 40], arr[n2*64 + 56], arr_index[n2*64 + 40], arr_index[n2*64 + 56], n2%2==0);
//         compareSwap(arr[n2*64 + 41], arr[n2*64 + 57], arr_index[n2*64 + 41], arr_index[n2*64 + 57], n2%2==0);
//         compareSwap(arr[n2*64 + 42], arr[n2*64 + 58], arr_index[n2*64 + 42], arr_index[n2*64 + 58], n2%2==0);
//         compareSwap(arr[n2*64 + 43], arr[n2*64 + 59], arr_index[n2*64 + 43], arr_index[n2*64 + 59], n2%2==0);
//         compareSwap(arr[n2*64 + 44], arr[n2*64 + 60], arr_index[n2*64 + 44], arr_index[n2*64 + 60], n2%2==0);
//         compareSwap(arr[n2*64 + 45], arr[n2*64 + 61], arr_index[n2*64 + 45], arr_index[n2*64 + 61], n2%2==0);
//         compareSwap(arr[n2*64 + 46], arr[n2*64 + 62], arr_index[n2*64 + 46], arr_index[n2*64 + 62], n2%2==0);
//         compareSwap(arr[n2*64 + 47], arr[n2*64 + 63], arr_index[n2*64 + 47], arr_index[n2*64 + 63], n2%2==0);
//     }

//     for(int n3 = 0; n3 < 1; n3++){
// #pragma HLS UNROLL
//         compareSwap(arr[n3*64], arr[n3*64 + 8], arr_index[n3*64], arr_index[n3*64 + 8], n3%2==0);
//         compareSwap(arr[n3*64 + 1], arr[n3*64 + 9], arr_index[n3*64 + 1], arr_index[n3*64 + 9], n3%2==0);
//         compareSwap(arr[n3*64 + 2], arr[n3*64 + 10], arr_index[n3*64 + 2], arr_index[n3*64 + 10], n3%2==0);
//         compareSwap(arr[n3*64 + 3], arr[n3*64 + 11], arr_index[n3*64 + 3], arr_index[n3*64 + 11], n3%2==0);
//         compareSwap(arr[n3*64 + 4], arr[n3*64 + 12], arr_index[n3*64 + 4], arr_index[n3*64 + 12], n3%2==0);
//         compareSwap(arr[n3*64 + 5], arr[n3*64 + 13], arr_index[n3*64 + 5], arr_index[n3*64 + 13], n3%2==0);
//         compareSwap(arr[n3*64 + 6], arr[n3*64 + 14], arr_index[n3*64 + 6], arr_index[n3*64 + 14], n3%2==0);
//         compareSwap(arr[n3*64 + 7], arr[n3*64 + 15], arr_index[n3*64 + 7], arr_index[n3*64 + 15], n3%2==0);

//         compareSwap(arr[n3*64 + 16], arr[n3*64 + 24], arr_index[n3*64 + 16], arr_index[n3*64 + 24], n3%2==0);
//         compareSwap(arr[n3*64 + 17], arr[n3*64 + 25], arr_index[n3*64 + 17], arr_index[n3*64 + 25], n3%2==0);
//         compareSwap(arr[n3*64 + 18], arr[n3*64 + 26], arr_index[n3*64 + 18], arr_index[n3*64 + 26], n3%2==0);
//         compareSwap(arr[n3*64 + 19], arr[n3*64 + 27], arr_index[n3*64 + 19], arr_index[n3*64 + 27], n3%2==0);
//         compareSwap(arr[n3*64 + 20], arr[n3*64 + 28], arr_index[n3*64 + 20], arr_index[n3*64 + 28], n3%2==0);
//         compareSwap(arr[n3*64 + 21], arr[n3*64 + 29], arr_index[n3*64 + 21], arr_index[n3*64 + 29], n3%2==0);
//         compareSwap(arr[n3*64 + 22], arr[n3*64 + 30], arr_index[n3*64 + 22], arr_index[n3*64 + 30], n3%2==0);
//         compareSwap(arr[n3*64 + 23], arr[n3*64 + 31], arr_index[n3*64 + 23], arr_index[n3*64 + 31], n3%2==0);

//         compareSwap(arr[n3*64 + 32], arr[n3*64 + 40], arr_index[n3*64 + 32], arr_index[n3*64 + 40], n3%2==0);
//         compareSwap(arr[n3*64 + 33], arr[n3*64 + 41], arr_index[n3*64 + 33], arr_index[n3*64 + 41], n3%2==0);
//         compareSwap(arr[n3*64 + 34], arr[n3*64 + 42], arr_index[n3*64 + 34], arr_index[n3*64 + 42], n3%2==0);
//         compareSwap(arr[n3*64 + 35], arr[n3*64 + 43], arr_index[n3*64 + 35], arr_index[n3*64 + 43], n3%2==0);
//         compareSwap(arr[n3*64 + 36], arr[n3*64 + 44], arr_index[n3*64 + 36], arr_index[n3*64 + 44], n3%2==0);
//         compareSwap(arr[n3*64 + 37], arr[n3*64 + 45], arr_index[n3*64 + 37], arr_index[n3*64 + 45], n3%2==0);
//         compareSwap(arr[n3*64 + 38], arr[n3*64 + 46], arr_index[n3*64 + 38], arr_index[n3*64 + 46], n3%2==0);
//         compareSwap(arr[n3*64 + 39], arr[n3*64 + 47], arr_index[n3*64 + 39], arr_index[n3*64 + 47], n3%2==0);
        
//         compareSwap(arr[n3*64 + 48], arr[n3*64 + 56], arr_index[n3*64 + 48], arr_index[n3*64 + 56], n3%2==0);
//         compareSwap(arr[n3*64 + 49], arr[n3*64 + 57], arr_index[n3*64 + 49], arr_index[n3*64 + 57], n3%2==0);
//         compareSwap(arr[n3*64 + 50], arr[n3*64 + 58], arr_index[n3*64 + 50], arr_index[n3*64 + 58], n3%2==0);
//         compareSwap(arr[n3*64 + 51], arr[n3*64 + 59], arr_index[n3*64 + 51], arr_index[n3*64 + 59], n3%2==0);
//         compareSwap(arr[n3*64 + 52], arr[n3*64 + 60], arr_index[n3*64 + 52], arr_index[n3*64 + 60], n3%2==0);
//         compareSwap(arr[n3*64 + 53], arr[n3*64 + 61], arr_index[n3*64 + 53], arr_index[n3*64 + 61], n3%2==0);
//         compareSwap(arr[n3*64 + 54], arr[n3*64 + 62], arr_index[n3*64 + 54], arr_index[n3*64 + 62], n3%2==0);
//         compareSwap(arr[n3*64 + 55], arr[n3*64 + 63], arr_index[n3*64 + 55], arr_index[n3*64 + 63], n3%2==0);
//     }

//     for(int n4 = 0; n4 < 1; n4++){
// #pragma HLS UNROLL
//         compareSwap(arr[n4*64], arr[n4*64 + 4], arr_index[n4*64], arr_index[n4*64 + 4], n4%2==0);
//         compareSwap(arr[n4*64 + 1], arr[n4*64 + 5], arr_index[n4*64 + 1], arr_index[n4*64 + 5], n4%2==0);
//         compareSwap(arr[n4*64 + 2], arr[n4*64 + 6], arr_index[n4*64 + 2], arr_index[n4*64 + 6], n4%2==0);
//         compareSwap(arr[n4*64 + 3], arr[n4*64 + 7], arr_index[n4*64 + 3], arr_index[n4*64 + 7], n4%2==0);
//         compareSwap(arr[n4*64 + 8], arr[n4*64 + 12], arr_index[n4*64 + 8], arr_index[n4*64 + 12], n4%2==0);
//         compareSwap(arr[n4*64 + 9], arr[n4*64 + 13], arr_index[n4*64 + 9], arr_index[n4*64 + 13], n4%2==0);
//         compareSwap(arr[n4*64 + 10], arr[n4*64 + 14], arr_index[n4*64 + 10], arr_index[n4*64 + 14], n4%2==0);
//         compareSwap(arr[n4*64 + 11], arr[n4*64 + 15], arr_index[n4*64 + 11], arr_index[n4*64 + 15], n4%2==0);
//         compareSwap(arr[n4*64 + 16], arr[n4*64 + 20], arr_index[n4*64 + 16], arr_index[n4*64 + 20], n4%2==0);
//         compareSwap(arr[n4*64 + 17], arr[n4*64 + 21], arr_index[n4*64 + 17], arr_index[n4*64 + 21], n4%2==0);
//         compareSwap(arr[n4*64 + 18], arr[n4*64 + 22], arr_index[n4*64 + 18], arr_index[n4*64 + 22], n4%2==0);
//         compareSwap(arr[n4*64 + 19], arr[n4*64 + 23], arr_index[n4*64 + 19], arr_index[n4*64 + 23], n4%2==0);
//         compareSwap(arr[n4*64 + 24], arr[n4*64 + 28], arr_index[n4*64 + 24], arr_index[n4*64 + 28], n4%2==0);
//         compareSwap(arr[n4*64 + 25], arr[n4*64 + 29], arr_index[n4*64 + 25], arr_index[n4*64 + 29], n4%2==0);
//         compareSwap(arr[n4*64 + 26], arr[n4*64 + 30], arr_index[n4*64 + 26], arr_index[n4*64 + 30], n4%2==0);
//         compareSwap(arr[n4*64 + 27], arr[n4*64 + 31], arr_index[n4*64 + 27], arr_index[n4*64 + 31], n4%2==0);
//         compareSwap(arr[n4*64 + 32], arr[n4*64 + 36], arr_index[n4*64 + 32], arr_index[n4*64 + 36], n4%2==0);
//         compareSwap(arr[n4*64 + 33], arr[n4*64 + 37], arr_index[n4*64 + 33], arr_index[n4*64 + 37], n4%2==0);
//         compareSwap(arr[n4*64 + 34], arr[n4*64 + 38], arr_index[n4*64 + 34], arr_index[n4*64 + 38], n4%2==0);
//         compareSwap(arr[n4*64 + 35], arr[n4*64 + 39], arr_index[n4*64 + 35], arr_index[n4*64 + 39], n4%2==0);

//         compareSwap(arr[n4*64 + 40], arr[n4*64 + 44], arr_index[n4*64 + 40], arr_index[n4*64 + 44], n4%2==0);
//         compareSwap(arr[n4*64 + 41], arr[n4*64 + 45], arr_index[n4*64 + 41], arr_index[n4*64 + 45], n4%2==0);
//         compareSwap(arr[n4*64 + 42], arr[n4*64 + 46], arr_index[n4*64 + 42], arr_index[n4*64 + 46], n4%2==0);
//         compareSwap(arr[n4*64 + 43], arr[n4*64 + 47], arr_index[n4*64 + 43], arr_index[n4*64 + 47], n4%2==0);

//         compareSwap(arr[n4*64 + 48], arr[n4*64 + 52], arr_index[n4*64 + 48], arr_index[n4*64 + 52], n4%2==0);
//         compareSwap(arr[n4*64 + 49], arr[n4*64 + 53], arr_index[n4*64 + 49], arr_index[n4*64 + 53], n4%2==0);
//         compareSwap(arr[n4*64 + 50], arr[n4*64 + 54], arr_index[n4*64 + 50], arr_index[n4*64 + 54], n4%2==0);
//         compareSwap(arr[n4*64 + 51], arr[n4*64 + 55], arr_index[n4*64 + 51], arr_index[n4*64 + 55], n4%2==0);

//         compareSwap(arr[n4*64 + 56], arr[n4*64 + 60], arr_index[n4*64 + 56], arr_index[n4*64 + 60], n4%2==0);
//         compareSwap(arr[n4*64 + 57], arr[n4*64 + 61], arr_index[n4*64 + 57], arr_index[n4*64 + 61], n4%2==0);
//         compareSwap(arr[n4*64 + 58], arr[n4*64 + 62], arr_index[n4*64 + 58], arr_index[n4*64 + 62], n4%2==0);
//         compareSwap(arr[n4*64 + 59], arr[n4*64 + 63], arr_index[n4*64 + 59], arr_index[n4*64 + 63], n4%2==0);
//     }

//     for(int n5 = 0; n5 < 1; n5++){
// #pragma HLS UNROLL
//         compareSwap(arr[n5*64], arr[n5*64 + 2], arr_index[n5*64], arr_index[n5*64 + 2], n5%2==0);
//         compareSwap(arr[n5*64 + 1], arr[n5*64 + 3], arr_index[n5*64 + 1], arr_index[n5*64 + 3], n5%2==0);
//         compareSwap(arr[n5*64 + 4], arr[n5*64 + 6], arr_index[n5*64 + 4], arr_index[n5*64 + 6], n5%2==0);
//         compareSwap(arr[n5*64 + 5], arr[n5*64 + 7], arr_index[n5*64 + 5], arr_index[n5*64 + 7], n5%2==0);
//         compareSwap(arr[n5*64 + 8], arr[n5*64 + 10], arr_index[n5*64 + 8], arr_index[n5*64 + 10], n5%2==0);
//         compareSwap(arr[n5*64 + 9], arr[n5*64 + 11], arr_index[n5*64 + 9], arr_index[n5*64 + 11], n5%2==0);
//         compareSwap(arr[n5*64 + 12], arr[n5*64 + 14], arr_index[n5*64 + 12], arr_index[n5*64 + 14], n5%2==0);
//         compareSwap(arr[n5*64 + 13], arr[n5*64 + 15], arr_index[n5*64 + 13], arr_index[n5*64 + 15], n5%2==0);

//         compareSwap(arr[n5*64 + 16], arr[n5*64 + 18], arr_index[n5*64 + 16], arr_index[n5*64 + 18], n5%2==0);
//         compareSwap(arr[n5*64 + 17], arr[n5*64 + 19], arr_index[n5*64 + 17], arr_index[n5*64 + 19], n5%2==0);
//         compareSwap(arr[n5*64 + 20], arr[n5*64 + 22], arr_index[n5*64 + 20], arr_index[n5*64 + 22], n5%2==0);
//         compareSwap(arr[n5*64 + 21], arr[n5*64 + 23], arr_index[n5*64 + 21], arr_index[n5*64 + 23], n5%2==0);
//         compareSwap(arr[n5*64 + 24], arr[n5*64 + 26], arr_index[n5*64 + 24], arr_index[n5*64 + 26], n5%2==0);
//         compareSwap(arr[n5*64 + 25], arr[n5*64 + 27], arr_index[n5*64 + 25], arr_index[n5*64 + 27], n5%2==0);
//         compareSwap(arr[n5*64 + 28], arr[n5*64 + 30], arr_index[n5*64 + 28], arr_index[n5*64 + 30], n5%2==0);
//         compareSwap(arr[n5*64 + 29], arr[n5*64 + 31], arr_index[n5*64 + 29], arr_index[n5*64 + 31], n5%2==0);
//         compareSwap(arr[n5*64 + 32], arr[n5*64 + 34], arr_index[n5*64 + 32], arr_index[n5*64 + 34], n5%2==0);
//         compareSwap(arr[n5*64 + 33], arr[n5*64 + 35], arr_index[n5*64 + 33], arr_index[n5*64 + 35], n5%2==0);
        
//         compareSwap(arr[n5*64 + 36], arr[n5*64 + 38], arr_index[n5*64 + 36], arr_index[n5*64 + 38], n5%2==0);
//         compareSwap(arr[n5*64 + 37], arr[n5*64 + 39], arr_index[n5*64 + 37], arr_index[n5*64 + 39], n5%2==0);
//         compareSwap(arr[n5*64 + 40], arr[n5*64 + 42], arr_index[n5*64 + 40], arr_index[n5*64 + 42], n5%2==0);
//         compareSwap(arr[n5*64 + 41], arr[n5*64 + 43], arr_index[n5*64 + 41], arr_index[n5*64 + 43], n5%2==0);
//         compareSwap(arr[n5*64 + 44], arr[n5*64 + 46], arr_index[n5*64 + 44], arr_index[n5*64 + 46], n5%2==0);
//         compareSwap(arr[n5*64 + 45], arr[n5*64 + 47], arr_index[n5*64 + 45], arr_index[n5*64 + 47], n5%2==0);
//         compareSwap(arr[n5*64 + 48], arr[n5*64 + 50], arr_index[n5*64 + 48], arr_index[n5*64 + 50], n5%2==0);
//         compareSwap(arr[n5*64 + 49], arr[n5*64 + 51], arr_index[n5*64 + 49], arr_index[n5*64 + 51], n5%2==0);
//         compareSwap(arr[n5*64 + 52], arr[n5*64 + 54], arr_index[n5*64 + 52], arr_index[n5*64 + 54], n5%2==0);
//         compareSwap(arr[n5*64 + 53], arr[n5*64 + 55], arr_index[n5*64 + 53], arr_index[n5*64 + 55], n5%2==0);
//         compareSwap(arr[n5*64 + 56], arr[n5*64 + 58], arr_index[n5*64 + 56], arr_index[n5*64 + 58], n5%2==0);
//         compareSwap(arr[n5*64 + 57], arr[n5*64 + 59], arr_index[n5*64 + 57], arr_index[n5*64 + 59], n5%2==0);
//         compareSwap(arr[n5*64 + 60], arr[n5*64 + 62], arr_index[n5*64 + 60], arr_index[n5*64 + 62], n5%2==0);
//         compareSwap(arr[n5*64 + 61], arr[n5*64 + 63], arr_index[n5*64 + 61], arr_index[n5*64 + 63], n5%2==0);
//     }

//     for(int n6 = 0; n6 < 1; n6++){
// #pragma HLS UNROLL
//         compareSwap(arr[n6*64], arr[n6*64 + 1], arr_index[n6*64], arr_index[n6*64 + 1], n6%2==0);
//         compareSwap(arr[n6*64 + 2], arr[n6*64 + 3], arr_index[n6*64 + 2], arr_index[n6*64 + 3], n6%2==0);
//         compareSwap(arr[n6*64 + 4], arr[n6*64 + 5], arr_index[n6*64 + 4], arr_index[n6*64 + 5], n6%2==0);
//         compareSwap(arr[n6*64 + 6], arr[n6*64 + 7], arr_index[n6*64 + 6], arr_index[n6*64 + 7], n6%2==0);
//         compareSwap(arr[n6*64 + 8], arr[n6*64 + 9], arr_index[n6*64 + 8], arr_index[n6*64 + 9], n6%2==0);
//         compareSwap(arr[n6*64 + 10], arr[n6*64 + 11], arr_index[n6*64 + 10], arr_index[n6*64 + 11], n6%2==0);
//         compareSwap(arr[n6*64 + 12], arr[n6*64 + 13], arr_index[n6*64 + 12], arr_index[n6*64 + 13], n6%2==0);
//         compareSwap(arr[n6*64 + 14], arr[n6*64 + 15], arr_index[n6*64 + 14], arr_index[n6*64 + 15], n6%2==0);
//         compareSwap(arr[n6*64 + 16], arr[n6*64 + 17], arr_index[n6*64 + 16], arr_index[n6*64 + 17], n6%2==0);
//         compareSwap(arr[n6*64 + 18], arr[n6*64 + 19], arr_index[n6*64 + 18], arr_index[n6*64 + 19], n6%2==0);
//         compareSwap(arr[n6*64 + 20], arr[n6*64 + 21], arr_index[n6*64 + 20], arr_index[n6*64 + 21], n6%2==0);
//         compareSwap(arr[n6*64 + 22], arr[n6*64 + 23], arr_index[n6*64 + 22], arr_index[n6*64 + 23], n6%2==0);
//         compareSwap(arr[n6*64 + 24], arr[n6*64 + 25], arr_index[n6*64 + 24], arr_index[n6*64 + 25], n6%2==0);
//         compareSwap(arr[n6*64 + 26], arr[n6*64 + 27], arr_index[n6*64 + 26], arr_index[n6*64 + 27], n6%2==0);
//         compareSwap(arr[n6*64 + 28], arr[n6*64 + 29], arr_index[n6*64 + 28], arr_index[n6*64 + 29], n6%2==0);
//         compareSwap(arr[n6*64 + 30], arr[n6*64 + 31], arr_index[n6*64 + 30], arr_index[n6*64 + 31], n6%2==0);
//         compareSwap(arr[n6*64 + 32], arr[n6*64 + 33], arr_index[n6*64 + 32], arr_index[n6*64 + 33], n6%2==0);
//         compareSwap(arr[n6*64 + 34], arr[n6*64 + 35], arr_index[n6*64 + 34], arr_index[n6*64 + 35], n6%2==0);
//         compareSwap(arr[n6*64 + 36], arr[n6*64 + 37], arr_index[n6*64 + 36], arr_index[n6*64 + 37], n6%2==0);
//         compareSwap(arr[n6*64 + 38], arr[n6*64 + 39], arr_index[n6*64 + 38], arr_index[n6*64 + 39], n6%2==0);
//         compareSwap(arr[n6*64 + 40], arr[n6*64 + 41], arr_index[n6*64 + 40], arr_index[n6*64 + 41], n6%2==0);
//         compareSwap(arr[n6*64 + 42], arr[n6*64 + 43], arr_index[n6*64 + 42], arr_index[n6*64 + 43], n6%2==0);
//         compareSwap(arr[n6*64 + 44], arr[n6*64 + 45], arr_index[n6*64 + 44], arr_index[n6*64 + 45], n6%2==0);
//         compareSwap(arr[n6*64 + 46], arr[n6*64 + 47], arr_index[n6*64 + 46], arr_index[n6*64 + 47], n6%2==0);
//         compareSwap(arr[n6*64 + 48], arr[n6*64 + 49], arr_index[n6*64 + 48], arr_index[n6*64 + 49], n6%2==0);
//         compareSwap(arr[n6*64 + 50], arr[n6*64 + 51], arr_index[n6*64 + 50], arr_index[n6*64 + 51], n6%2==0);
//         compareSwap(arr[n6*64 + 52], arr[n6*64 + 53], arr_index[n6*64 + 52], arr_index[n6*64 + 53], n6%2==0);
//         compareSwap(arr[n6*64 + 54], arr[n6*64 + 55], arr_index[n6*64 + 54], arr_index[n6*64 + 55], n6%2==0);
//         compareSwap(arr[n6*64 + 56], arr[n6*64 + 57], arr_index[n6*64 + 56], arr_index[n6*64 + 57], n6%2==0);
//         compareSwap(arr[n6*64 + 58], arr[n6*64 + 59], arr_index[n6*64 + 58], arr_index[n6*64 + 59], n6%2==0);
//         compareSwap(arr[n6*64 + 60], arr[n6*64 + 61], arr_index[n6*64 + 60], arr_index[n6*64 + 61], n6%2==0);
//         compareSwap(arr[n6*64 + 62], arr[n6*64 + 63], arr_index[n6*64 + 62], arr_index[n6*64 + 63], n6%2==0);
//     }
    
}

