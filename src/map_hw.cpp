#include "map_hw.h"

#include "hls_stream.h"

namespace {

typedef ap_uint<7> BlCount;
typedef HashStateT HashState;
typedef HashStateT DenseBase;
typedef ap_uint<HASH_BITS> BlHash;
typedef ap_uint<6> FineCode;

static const int DENSE_TAG = BL_CAP + 1;

struct BuildPkt {
    Point point;
    BlHash hash;
    FineCode fine_code;
};

struct ReplayPkt {
    Point point;
    BlHash hash;
    DenseBase dense_base;
};

static inline int hash_state_addr(int hash)
{
#pragma HLS INLINE
    return hash >> 1;
}

static inline HashState read_hash_state(
    HashState hash_state0[HASH_BANK_DEPTH],
    HashState hash_state1[HASH_BANK_DEPTH],
    int hash)
{
#pragma HLS INLINE
    int addr = hash_state_addr(hash);
    if ((hash & 1) == 0)
    {
        return hash_state0[addr];
    }
    return hash_state1[addr];
}

static inline void write_hash_state(
    HashState hash_state0[HASH_BANK_DEPTH],
    HashState hash_state1[HASH_BANK_DEPTH],
    int hash,
    HashState value)
{
#pragma HLS INLINE
    int addr = hash_state_addr(hash);
    if ((hash & 1) == 0)
    {
        hash_state0[addr] = value;
    }
    else
    {
        hash_state1[addr] = value;
    }
}

static inline int dense_count_addr(int dense_block_index)
{
#pragma HLS INLINE
    int dense_base = dense_block_index >> 6;
    int fine_code = dense_block_index & 63;
    int local_fine = fine_code >> 2;
    return dense_base * FINE_PER_BANK + local_fine;
}

static inline BlCount read_dense_count(
    BlCount dense_count0[DENSE_COUNT_DEPTH],
    BlCount dense_count1[DENSE_COUNT_DEPTH],
    BlCount dense_count2[DENSE_COUNT_DEPTH],
    BlCount dense_count3[DENSE_COUNT_DEPTH],
    int dense_block_index)
{
#pragma HLS INLINE
    int bank = dense_block_index & 3;
    int addr = dense_count_addr(dense_block_index);
    if (bank == 0)
    {
        return dense_count0[addr];
    }
    if (bank == 1)
    {
        return dense_count1[addr];
    }
    if (bank == 2)
    {
        return dense_count2[addr];
    }
    return dense_count3[addr];
}

static inline void write_dense_count(
    BlCount dense_count0[DENSE_COUNT_DEPTH],
    BlCount dense_count1[DENSE_COUNT_DEPTH],
    BlCount dense_count2[DENSE_COUNT_DEPTH],
    BlCount dense_count3[DENSE_COUNT_DEPTH],
    int dense_block_index,
    BlCount value)
{
#pragma HLS INLINE
    int bank = dense_block_index & 3;
    int addr = dense_count_addr(dense_block_index);
    if (bank == 0)
    {
        dense_count0[addr] = value;
    }
    else if (bank == 1)
    {
        dense_count1[addr] = value;
    }
    else if (bank == 2)
    {
        dense_count2[addr] = value;
    }
    else
    {
        dense_count3[addr] = value;
    }
}

static inline int axis_idx(
    type_point data_value,
    type_point data_min,
    type_point voxel_split_unit,
    int split_axis_size)
{
#pragma HLS INLINE
    int axis_index = 0;
    if (data_value > data_min)
    {
        axis_index = static_cast<int>((data_value - data_min) / voxel_split_unit);
    }
    if (axis_index >= split_axis_size)
    {
        axis_index = split_axis_size - 1;
    }
    if (axis_index < 0)
    {
        axis_index = 0;
    }
    return axis_index;
}

static inline int hash_idx(
    int x_index,
    int y_index,
    int z_index,
    int ny,
    int nz,
    int voxel_count_arg)
{
#pragma HLS INLINE
    int hash = x_index * ny * nz +
               y_index * nz +
               z_index;
    if (hash >= voxel_count_arg)
    {
        hash = voxel_count_arg - 1;
    }
    if (hash < 0)
    {
        hash = 0;
    }
    return hash;
}

static inline int hash_point(
    const Point& point,
    type_point xmin,
    type_point ymin,
    type_point zmin,
    type_point voxel_split_unit,
    int nx,
    int ny,
    int nz,
    int voxel_count_arg)
{
#pragma HLS INLINE
    int x_index = axis_idx(
        point.x,
        xmin,
        voxel_split_unit,
        nx);
    int y_index = axis_idx(
        point.y,
        ymin,
        voxel_split_unit,
        ny);
    int z_index = axis_idx(
        point.z,
        zmin,
        voxel_split_unit,
        nz);

    return hash_idx(
        x_index,
        y_index,
        z_index,
        ny,
        nz,
        voxel_count_arg);
}

static inline int fine_code_of(
    const Point& point,
    type_point xmin,
    type_point ymin,
    type_point zmin,
    type_point voxel_split_unit,
    int hash,
    int ny,
    int nz)
{
#pragma HLS INLINE
    int x_gain = ny * nz;
    int y_gain = nz;
    int x_index = hash / x_gain;
    int y_index = (hash - x_index * x_gain) / y_gain;
    int z_index = hash - x_index * x_gain - y_index * y_gain;
    type_point cell_x = xmin + x_index * voxel_split_unit;
    type_point cell_y = ymin + y_index * voxel_split_unit;
    type_point cell_z = zmin + z_index * voxel_split_unit;
    type_point depth1_split_unit = voxel_split_unit / 2;
    type_point depth2_split_unit = voxel_split_unit / 4;

    int x_depth1 = (point.x - cell_x) >= depth1_split_unit;
    int y_depth1 = (point.y - cell_y) >= depth1_split_unit;
    int z_depth1 = (point.z - cell_z) >= depth1_split_unit;
    type_point child_xmin = cell_x + (x_depth1 ? depth1_split_unit : type_point(0));
    type_point child_ymin = cell_y + (y_depth1 ? depth1_split_unit : type_point(0));
    type_point child_zmin = cell_z + (z_depth1 ? depth1_split_unit : type_point(0));
    int x_depth2 = (point.x - child_xmin) >= depth2_split_unit;
    int y_depth2 = (point.y - child_ymin) >= depth2_split_unit;
    int z_depth2 = (point.z - child_zmin) >= depth2_split_unit;

    int code = 0;
    code |= x_depth1 << 5;
    code |= y_depth1 << 4;
    code |= z_depth1 << 3;
    code |= x_depth2 << 2;
    code |= y_depth2 << 1;
    code |= z_depth2 << 0;
    return code;
}

static inline int coarse_point_addr(int hash, int slot)
{
#pragma HLS INLINE
    int local_hash = hash >> 1;
    return local_hash * BL_CAP + slot;
}

static inline Point read_coarse_point(
    Point* coarse_bl0,
    Point* coarse_bl1,
    int hash,
    int slot)
{
#pragma HLS INLINE
    int bank = hash & 1;
    int addr = coarse_point_addr(hash, slot);
    if (bank == 0)
    {
        return coarse_bl0[addr];
    }
    return coarse_bl1[addr];
}

static inline void write_coarse_point(
    Point* coarse_bl0,
    Point* coarse_bl1,
    int hash,
    int slot,
    const Point& point)
{
#pragma HLS INLINE
    int bank = hash & 1;
    int addr = coarse_point_addr(hash, slot);
    if (bank == 0)
    {
        coarse_bl0[addr] = point;
    }
    else
    {
        coarse_bl1[addr] = point;
    }
}

static inline int dense_point_addr(
    int dense_base,
    int fine_code,
    int slot)
{
#pragma HLS INLINE
    int local_fine = fine_code >> 2;
    int local_block = dense_base * FINE_PER_BANK + local_fine;
    return local_block * BL_CAP + slot;
}

static inline void put_dense_bank(
    Point* dense_bl0,
    Point* dense_bl1,
    Point* dense_bl2,
    Point* dense_bl3,
    int fine_code,
    int addr,
    const Point& point)
{
#pragma HLS INLINE
    int bank = fine_code & 3;
    if (bank == 0)
    {
        dense_bl0[addr] = point;
    }
    else if (bank == 1)
    {
        dense_bl1[addr] = point;
    }
    else if (bank == 2)
    {
        dense_bl2[addr] = point;
    }
    else
    {
        dense_bl3[addr] = point;
    }
}

static void clear_hash(
    int voxel_count_arg,
    HashState hash_state0[HASH_BANK_DEPTH],
    HashState hash_state1[HASH_BANK_DEPTH])
{
#pragma HLS INLINE off
zero_hash_state:
    for (int hash = 0; hash < voxel_count_arg; ++hash)
    {
#pragma HLS LOOP_TRIPCOUNT max=VOXEL_MAX min=1
#pragma HLS PIPELINE II=1
        write_hash_state(
            hash_state0,
            hash_state1,
            hash,
            0);
    }
}

static void clear_dense_counts(
    BlCount dense_count0[DENSE_COUNT_DEPTH],
    BlCount dense_count1[DENSE_COUNT_DEPTH],
    BlCount dense_count2[DENSE_COUNT_DEPTH],
    BlCount dense_count3[DENSE_COUNT_DEPTH])
{
#pragma HLS INLINE off
zero_dense_counts:
    for (int i = 0; i < DENSE_BL_MAX; ++i)
    {
#pragma HLS LOOP_TRIPCOUNT max=DENSE_BL_MAX min=1
#pragma HLS PIPELINE II=1
        write_dense_count(
            dense_count0,
            dense_count1,
            dense_count2,
            dense_count3,
            i,
            0);
    }
}

static void read_build(
    Point* ref_points,
    hls::stream<Point>& append_points,
    bool use_append_fifo,
    int reference_set_size,
    type_point xmin,
    type_point ymin,
    type_point zmin,
    type_point voxel_split_unit,
    int nx,
    int ny,
    int nz,
    int voxel_count_arg,
    hls::stream<BuildPkt>& build_stream)
{
#pragma HLS INLINE off
read_build_stream:
    for (int i = 0; i < reference_set_size; ++i)
    {
#pragma HLS LOOP_TRIPCOUNT max=REF_TEST_COUNT min=1
#pragma HLS PIPELINE II=1
        BuildPkt packet;
        Point point;
        if (use_append_fifo) point = append_points.read();
        else point = ref_points[i];
        int hash = hash_point(
            point,
            xmin,
            ymin,
            zmin,
            voxel_split_unit,
            nx,
            ny,
            nz,
            voxel_count_arg);
        int fine_code = fine_code_of(
            point,
            xmin,
            ymin,
            zmin,
            voxel_split_unit,
            hash,
            ny,
            nz);

        packet.point = point;
        packet.hash = static_cast<BlHash>(hash);
        packet.fine_code = static_cast<FineCode>(fine_code);
        build_stream.write(packet);
    }
}

static inline void put_dense_point(
    const Point& point,
    int dense_base,
    int fine_code,
    Point* dense_bl0,
    Point* dense_bl1,
    Point* dense_bl2,
    Point* dense_bl3,
    BlCount dense_count0[DENSE_COUNT_DEPTH],
    BlCount dense_count1[DENSE_COUNT_DEPTH],
    BlCount dense_count2[DENSE_COUNT_DEPTH],
    BlCount dense_count3[DENSE_COUNT_DEPTH])
{
#pragma HLS INLINE
    int dense_block_index = dense_base * FINE_BL_COUNT + fine_code;
    int dense_slot = static_cast<int>(
        read_dense_count(
            dense_count0,
            dense_count1,
            dense_count2,
            dense_count3,
            dense_block_index));
    if (dense_slot < BL_CAP)
    {
        int dense_addr = dense_point_addr(dense_base, fine_code, dense_slot);
        put_dense_bank(
            dense_bl0,
            dense_bl1,
            dense_bl2,
            dense_bl3,
            fine_code,
            dense_addr,
            point);
        write_dense_count(
            dense_count0,
            dense_count1,
            dense_count2,
            dense_count3,
            dense_block_index,
            static_cast<BlCount>(dense_slot + 1));
    }
}

static void write_blocks(
    Point* coarse_bl0,
    Point* coarse_bl1,
    Point* dense_bl0,
    Point* dense_bl1,
    Point* dense_bl2,
    Point* dense_bl3,
    int reference_set_size,
    HashState hash_state0[HASH_BANK_DEPTH],
    HashState hash_state1[HASH_BANK_DEPTH],
    BlCount dense_count0[DENSE_COUNT_DEPTH],
    BlCount dense_count1[DENSE_COUNT_DEPTH],
    BlCount dense_count2[DENSE_COUNT_DEPTH],
    BlCount dense_count3[DENSE_COUNT_DEPTH],
    BlHash dense_hash_list[DENSE_GROUP_MAX],
    hls::stream<BuildPkt>& build_stream,
    int& dense_hash_count)
{
#pragma HLS INLINE off

write_bl:
    for (int i = 0; i < reference_set_size; ++i)
    {
#pragma HLS LOOP_TRIPCOUNT max=REF_TEST_COUNT min=1
#pragma HLS PIPELINE II=2
        BuildPkt packet = build_stream.read();
        int hash = static_cast<int>(packet.hash);
        int fine_code = static_cast<int>(packet.fine_code);
        int hash_state = static_cast<int>(
            read_hash_state(
                hash_state0,
                hash_state1,
                hash));

        if (hash_state >= DENSE_TAG)
        {
            int dense_base = hash_state - DENSE_TAG;
            put_dense_point(
                packet.point,
                dense_base,
                fine_code,
                dense_bl0,
                dense_bl1,
                dense_bl2,
                dense_bl3,
                dense_count0,
                dense_count1,
                dense_count2,
                dense_count3);
        }
        else
        {
            int coarse_slot = hash_state;
            if (coarse_slot < BL_CAP)
            {
                write_coarse_point(
                    coarse_bl0,
                    coarse_bl1,
                    hash,
                    coarse_slot,
                    packet.point);
                HashState new_hash_state =
                    static_cast<HashState>(coarse_slot + 1);
                write_hash_state(
                    hash_state0,
                    hash_state1,
                    hash,
                    new_hash_state);
            }
            else if (dense_hash_count < DENSE_GROUP_MAX)
            {
                int new_dense_base = dense_hash_count;
                dense_hash_count++;
                HashState new_hash_state =
                    static_cast<HashState>(DENSE_TAG + new_dense_base);
                write_hash_state(
                    hash_state0,
                    hash_state1,
                    hash,
                    new_hash_state);
                dense_hash_list[new_dense_base] = packet.hash;

                put_dense_point(
                    packet.point,
                    new_dense_base,
                    fine_code,
                    dense_bl0,
                    dense_bl1,
                    dense_bl2,
                    dense_bl3,
                    dense_count0,
                    dense_count1,
                    dense_count2,
                    dense_count3);
            }
        }
    }
}

static void build_blocks(
    Point* ref_points,
    hls::stream<Point>& append_points,
    bool use_append_fifo,
    Point* coarse_bl0,
    Point* coarse_bl1,
    Point* dense_bl0,
    Point* dense_bl1,
    Point* dense_bl2,
    Point* dense_bl3,
    int reference_set_size,
    HashState hash_state0[HASH_BANK_DEPTH],
    HashState hash_state1[HASH_BANK_DEPTH],
    BlCount dense_count0[DENSE_COUNT_DEPTH],
    BlCount dense_count1[DENSE_COUNT_DEPTH],
    BlCount dense_count2[DENSE_COUNT_DEPTH],
    BlCount dense_count3[DENSE_COUNT_DEPTH],
    BlHash dense_hash_list[DENSE_GROUP_MAX],
    type_point xmin,
    type_point ymin,
    type_point zmin,
    type_point voxel_split_unit,
    int nx,
    int ny,
    int nz,
    int voxel_count_arg,
    int& dense_hash_count)
{
#pragma HLS INLINE off
    hls::stream<BuildPkt> build_stream("spatial_block_build_stream");
#pragma HLS STREAM variable=build_stream depth=BUILD_FIFO_DEPTH
#pragma HLS DATAFLOW

    read_build(
        ref_points,
        append_points,
        use_append_fifo,
        reference_set_size,
        xmin,
        ymin,
        zmin,
        voxel_split_unit,
        nx,
        ny,
        nz,
        voxel_count_arg,
        build_stream);

    write_blocks(
        coarse_bl0,
        coarse_bl1,
        dense_bl0,
        dense_bl1,
        dense_bl2,
        dense_bl3,
        reference_set_size,
        hash_state0,
        hash_state1,
        dense_count0,
        dense_count1,
        dense_count2,
        dense_count3,
        dense_hash_list,
        build_stream,
        dense_hash_count);
}

static void read_replay(
    Point* coarse_bl0,
    Point* coarse_bl1,
    int dense_hash_begin,
    int dense_hash_end,
    BlHash dense_hash_list[DENSE_GROUP_MAX],
    hls::stream<ReplayPkt>& replay_stream)
{
#pragma HLS INLINE off
read_replay_group:
    for (int dense_base = dense_hash_begin; dense_base < dense_hash_end; ++dense_base)
    {
#pragma HLS LOOP_TRIPCOUNT max=DENSE_GROUP_MAX min=1
        int hash = static_cast<int>(dense_hash_list[dense_base]);

    replay_read_pts:
        for (int slot = 0; slot < BL_CAP; ++slot)
        {
#pragma HLS PIPELINE II=1
            ReplayPkt packet;
            packet.point = read_coarse_point(
                coarse_bl0,
                coarse_bl1,
                hash,
                slot);
            packet.hash = static_cast<BlHash>(hash);
            packet.dense_base = static_cast<DenseBase>(dense_base);
            replay_stream.write(packet);
        }
    }
}

static void write_replay(
    Point* dense_bl0,
    Point* dense_bl1,
    Point* dense_bl2,
    Point* dense_bl3,
    int dense_hash_begin,
    int dense_hash_end,
    BlCount dense_count0[DENSE_COUNT_DEPTH],
    BlCount dense_count1[DENSE_COUNT_DEPTH],
    BlCount dense_count2[DENSE_COUNT_DEPTH],
    BlCount dense_count3[DENSE_COUNT_DEPTH],
    type_point xmin,
    type_point ymin,
    type_point zmin,
    type_point voxel_split_unit,
    int ny,
    int nz,
    hls::stream<ReplayPkt>& replay_stream)
{
#pragma HLS INLINE off
write_replay_group:
    for (int dense_base = dense_hash_begin; dense_base < dense_hash_end; ++dense_base)
    {
#pragma HLS LOOP_TRIPCOUNT max=DENSE_GROUP_MAX min=1

    replay_write_pts:
        for (int slot = 0; slot < BL_CAP; ++slot)
        {
#pragma HLS PIPELINE II=1
            ReplayPkt packet = replay_stream.read();
            int hash = static_cast<int>(packet.hash);
            int dense_base_int = static_cast<int>(packet.dense_base);
            int fine_code = fine_code_of(
                packet.point,
                xmin,
                ymin,
                zmin,
                voxel_split_unit,
                hash,
                ny,
                nz);

            put_dense_point(
                packet.point,
                dense_base_int,
                fine_code,
                dense_bl0,
                dense_bl1,
                dense_bl2,
                dense_bl3,
                dense_count0,
                dense_count1,
                dense_count2,
                dense_count3);
        }
    }
}

static void replay_blocks(
    Point* coarse_bl0,
    Point* coarse_bl1,
    Point* dense_bl0,
    Point* dense_bl1,
    Point* dense_bl2,
    Point* dense_bl3,
    int dense_hash_begin,
    int dense_hash_end,
    BlHash dense_hash_list[DENSE_GROUP_MAX],
    BlCount dense_count0[DENSE_COUNT_DEPTH],
    BlCount dense_count1[DENSE_COUNT_DEPTH],
    BlCount dense_count2[DENSE_COUNT_DEPTH],
    BlCount dense_count3[DENSE_COUNT_DEPTH],
    type_point xmin,
    type_point ymin,
    type_point zmin,
    type_point voxel_split_unit,
    int ny,
    int nz)
{
#pragma HLS INLINE off
    hls::stream<ReplayPkt> replay_stream("spatial_block_replay_stream");
#pragma HLS STREAM variable=replay_stream depth=REPLAY_FIFO_DEPTH
#pragma HLS DATAFLOW

    read_replay(
        coarse_bl0,
        coarse_bl1,
        dense_hash_begin,
        dense_hash_end,
        dense_hash_list,
        replay_stream);

    write_replay(
        dense_bl0,
        dense_bl1,
        dense_bl2,
        dense_bl3,
        dense_hash_begin,
        dense_hash_end,
        dense_count0,
        dense_count1,
        dense_count2,
        dense_count3,
        xmin,
        ymin,
        zmin,
        voxel_split_unit,
        ny,
        nz,
        replay_stream);
}

static void block_build_local(
    Point* ref_points,
    hls::stream<Point>& append_points,
    bool use_append_fifo,
    Point* coarse_bl0,
    Point* coarse_bl1,
    Point* dense_bl0,
    Point* dense_bl1,
    Point* dense_bl2,
    Point* dense_bl3,
    int reference_set_size,
    int voxel_count_arg,
    type_point xmin,
    type_point ymin,
    type_point zmin,
    type_point voxel_split_unit,
    int nx,
    int ny,
    int nz,
    HashState hash_state0[HASH_BANK_DEPTH],
    HashState hash_state1[HASH_BANK_DEPTH],
    BlCount dense_count0[DENSE_COUNT_DEPTH],
    BlCount dense_count1[DENSE_COUNT_DEPTH],
    BlCount dense_count2[DENSE_COUNT_DEPTH],
    BlCount dense_count3[DENSE_COUNT_DEPTH],
    int& dense_hash_count)
{
#pragma HLS INLINE off
    static BlHash dense_hash_list[DENSE_GROUP_MAX];
#pragma HLS BIND_STORAGE variable=dense_hash_list type=ram_2p impl=bram


    int replay_start = dense_hash_count;
    build_blocks(
        ref_points,
        append_points,
        use_append_fifo,
        coarse_bl0,
        coarse_bl1,
        dense_bl0,
        dense_bl1,
        dense_bl2,
        dense_bl3,
        reference_set_size,
        hash_state0,
        hash_state1,
        dense_count0,
        dense_count1,
        dense_count2,
        dense_count3,
        dense_hash_list,
        xmin,
        ymin,
        zmin,
        voxel_split_unit,
        nx,
        ny,
        nz,
        voxel_count_arg,
        dense_hash_count);

    replay_blocks(
        coarse_bl0,
        coarse_bl1,
        dense_bl0,
        dense_bl1,
        dense_bl2,
        dense_bl3,
        replay_start,
        dense_hash_count,
        dense_hash_list,
        dense_count0,
        dense_count1,
        dense_count2,
        dense_count3,
        xmin,
        ymin,
        zmin,
        voxel_split_unit,
        ny,
        nz);

}

} // namespace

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
    unsigned int mode)
{
#pragma HLS INTERFACE mode=m_axi depth=QUERY_MAX port=result_hw bundle=gmem0 num_write_outstanding=64 max_write_burst_length=256
#pragma HLS INTERFACE mode=m_axi depth=REF_DEPTH port=ref_points bundle=gmem1 num_read_outstanding=64 max_read_burst_length=256
#pragma HLS INTERFACE mode=m_axi depth=QUERY_MAX port=query_set bundle=gmem2 num_read_outstanding=64 max_read_burst_length=256
#pragma HLS INTERFACE mode=m_axi depth=COARSE_BANK_DEPTH port=coarse_bl0 bundle=gmem3 num_read_outstanding=64 num_write_outstanding=64 max_read_burst_length=256 max_write_burst_length=256
#pragma HLS INTERFACE mode=m_axi depth=COARSE_BANK_DEPTH port=coarse_bl1 bundle=gmem4 num_read_outstanding=64 num_write_outstanding=64 max_read_burst_length=256 max_write_burst_length=256
#pragma HLS INTERFACE mode=m_axi depth=DENSE_BANK_DEPTH port=dense_bl0 bundle=gmem5 num_read_outstanding=64 num_write_outstanding=64 max_read_burst_length=256 max_write_burst_length=256
#pragma HLS INTERFACE mode=m_axi depth=DENSE_BANK_DEPTH port=dense_bl1 bundle=gmem6 num_read_outstanding=64 num_write_outstanding=64 max_read_burst_length=256 max_write_burst_length=256
#pragma HLS INTERFACE mode=m_axi depth=DENSE_BANK_DEPTH port=dense_bl2 bundle=gmem7 num_read_outstanding=64 num_write_outstanding=64 max_read_burst_length=256 max_write_burst_length=256
#pragma HLS INTERFACE mode=m_axi depth=DENSE_BANK_DEPTH port=dense_bl3 bundle=gmem8 num_read_outstanding=64 num_write_outstanding=64 max_read_burst_length=256 max_write_burst_length=256

#pragma HLS INTERFACE mode=s_axilite port=reference_set_size bundle=control
#pragma HLS INTERFACE mode=s_axilite port=q_set_size bundle=control
#pragma HLS INTERFACE mode=s_axilite port=voxel_count_arg bundle=control
#pragma HLS INTERFACE mode=s_axilite port=xmin bundle=control
#pragma HLS INTERFACE mode=s_axilite port=ymin bundle=control
#pragma HLS INTERFACE mode=s_axilite port=zmin bundle=control
#pragma HLS INTERFACE mode=s_axilite port=unit_hw bundle=control
#pragma HLS INTERFACE mode=s_axilite port=nx bundle=control
#pragma HLS INTERFACE mode=s_axilite port=ny bundle=control
#pragma HLS INTERFACE mode=s_axilite port=nz bundle=control
#pragma HLS INTERFACE mode=s_axilite port=mode bundle=control
#pragma HLS INTERFACE mode=s_axilite port=return bundle=control

    static HashState hash_state0[HASH_BANK_DEPTH];
    static HashState hash_state1[HASH_BANK_DEPTH];
    static BlCount dense_count0[DENSE_COUNT_DEPTH];
    static BlCount dense_count1[DENSE_COUNT_DEPTH];
    static BlCount dense_count2[DENSE_COUNT_DEPTH];
    static BlCount dense_count3[DENSE_COUNT_DEPTH];
    static int dense_used = 0;
#pragma HLS BIND_STORAGE variable=hash_state0 type=ram_2p impl=bram
#pragma HLS BIND_STORAGE variable=hash_state1 type=ram_2p impl=bram
#pragma HLS BIND_STORAGE variable=dense_count0 type=ram_2p impl=bram
#pragma HLS BIND_STORAGE variable=dense_count1 type=ram_2p impl=bram
#pragma HLS BIND_STORAGE variable=dense_count2 type=ram_2p impl=bram
#pragma HLS BIND_STORAGE variable=dense_count3 type=ram_2p impl=bram

    hls::stream<Point> append_points("append_points");
#pragma HLS STREAM variable=append_points depth=QUERY_MAX
#pragma HLS BIND_STORAGE variable=append_points type=fifo impl=bram
    const ap_uint<14> query_count = q_set_size;
    static_assert(QUERY_MAX < (1 << 14), "Query count exceeds 14-bit representation.");
    const ap_uint<19> voxel_count = voxel_count_arg;
    static_assert(VOXEL_MAX < (1 << 19), "Voxel count exceeds 19-bit representation.");
    if (mode > SEARCH_ONLY) return;
    if (mode == REBUILD) {
        clear_hash(VOXEL_MAX, hash_state0, hash_state1);
        clear_dense_counts(
            dense_count0, dense_count1,
            dense_count2, dense_count3);
    }
    if (mode == FIRST_BUILD || mode == REBUILD)
        dense_used = 0;
    int phases = (mode == FIRST_BUILD && query_count > 0) ? 2 : 1;
phase_loop:
    for (int phase = 0; phase < phases; ++phase) {
#pragma HLS LOOP_TRIPCOUNT min=1 max=2
        const bool search_only = mode == SEARCH_ONLY;
        const bool use_append_fifo = mode == SEARCH_ADD || phase == 1;
        int append_count = 0;
        if (use_append_fifo || search_only) {
            search_bl(
                result_hw,
                query_set,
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
                query_count,
                xmin,
                ymin,
                zmin,
                unit_hw,
                nx,
                ny,
                nz,
                voxel_count,
                append_points,
                append_count,
                !search_only);

        }
        if (search_only) break;
        int dense_hash_count = dense_used;
        block_build_local(
            ref_points,
            append_points,
            use_append_fifo,
            coarse_bl0,
            coarse_bl1,
            dense_bl0,
            dense_bl1,
            dense_bl2,
            dense_bl3,
            use_append_fifo ? append_count : reference_set_size,
            voxel_count,
            xmin,
            ymin,
            zmin,
            unit_hw,
            nx,
            ny,
            nz,
            hash_state0,
            hash_state1,
            dense_count0,
            dense_count1,
            dense_count2,
            dense_count3,
            dense_hash_count);
        dense_used = dense_hash_count;
    }
}
