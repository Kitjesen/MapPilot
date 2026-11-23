#pragma once
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <pcl/point_types.h>
namespace lingtu::ltlio::detail {
/*
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Derived from hku-mars/ikd-Tree:
 * https://github.com/hku-mars/ikd-Tree
 *
 * Chinese comments are based on KennyWGH/ikd-Tree-detailed:
 * https://github.com/KennyWGH/ikd-Tree-detailed
 *
 * Original author: Yixi Cai
 * Modified for elevator-lio.
 */

#define EPSS 1e-6
#define Minimal_Unbalanced_Tree_Size 10
#define Multi_Thread_Rebuild_Point_Num 1500
#define DOWNSAMPLE_SWITCH true
#define ForceRebuildPercentage 0.2

//  定义box（一个box由min&max顶点定义）。
struct BoxPointType{
    float vertex_min[3];
    float vertex_max[3];
};

//  枚举ikdtree中的所有操作。
enum operation_set {ADD_POINT, DELETE_POINT, DELETE_BOX, ADD_BOX, DOWNSAMPLE_DELETE, PUSH_DOWN};

// Dynamic queue for concurrent rebuild operation logging (replaces 80 MB inline array).
template <typename T>
class OperationQueue {
public:
    void pop() {
        if (!q_.empty()) q_.pop_front();
    }
    const T &front() const { return q_.front(); }
    void clear() { q_.clear(); }
    void push(const T &op) { q_.push_back(op); }
    bool empty() const { return q_.empty(); }
    int size() const { return static_cast<int>(q_.size()); }

private:
    std::deque<T> q_;
};

template <typename PointType>
struct KD_TREE_TEST_ACCESS;

template<typename PointType>
class KD_TREE{
public:
    using PointVector = std::vector<PointType, Eigen::aligned_allocator<PointType>>;
    using Ptr = std::shared_ptr<KD_TREE<PointType>>;

#ifdef LINGTU_IKD_TREE_TESTING
    struct RebuildDiagnostics
    {
        std::uint64_t queued = 0;
        std::uint64_t started = 0;
        std::uint64_t completed = 0;
        std::uint64_t canceled = 0;
        std::uint64_t flattened = 0;
        bool active = false;
        bool accepting = true;
    };
#endif
    
    struct KD_TREE_NODE{
        PointType point;                            // 数据点
        uint8_t division_axis;                      // 分割轴
        int TreeSize = 1;                           // 总节点数
        int invalid_point_num = 0;                  // label为删除的点的数量
        int down_del_num = 0;
        bool point_deleted = false;
        bool tree_deleted = false;                  // 整个tree标记为删除
        bool point_downsample_deleted = false;
        bool tree_downsample_deleted = false;
        bool need_push_down_to_left = false;
        bool need_push_down_to_right = false;
        bool working_flag = false;
        std::atomic<bool> has_pending_push{false};
        float radius_sq;
        std::mutex push_down_mutex_lock;
        float node_range_x[2], node_range_y[2], node_range_z[2];    // tree对应的包络Box
        KD_TREE_NODE *left_son_ptr = nullptr;       // 左子树
        KD_TREE_NODE *right_son_ptr = nullptr;      // 右子树
        KD_TREE_NODE *father_ptr = nullptr;         // 父树
        // For paper data record
        float alpha_del;
        float alpha_bal;
    };

    struct Operation_Logger_Type{
        PointType point;
        BoxPointType boxpoint;
        bool tree_deleted, tree_downsample_deleted;
        operation_set op;
    };

    //  在近邻搜索过程中，用于缓存candidates的类型
    struct PointType_CMP{
        PointType point;
        float dist = 0.0;
        PointType_CMP (const PointType &p = PointType(), float d = INFINITY){
            this->point = p;
            this->dist = d;
        }
        bool operator < (const PointType_CMP &a)const{
            // One exact ordering for the heap and candidate replacement.
            // Equal-distance geometry must not depend on the tree's shape.
            if (dist != a.dist) return dist < a.dist;
            if (point.x != a.point.x) return point.x < a.point.x;
            if (point.y != a.point.y) return point.y < a.point.y;
            return point.z < a.point.z;
        }    
    };
    //  在近邻搜索过程中，用于缓存candidates的数据结构
    class MANUAL_HEAP{
        public:
            MANUAL_HEAP(PointType_CMP *storage, int max_capacity)
                : cap(max_capacity), heap(storage) {}

            void pop(){
                if (heap_size == 0) return;
                heap[0] = heap[heap_size-1];
                heap_size--;
                MoveDown(0);
                return;
            }

            const PointType_CMP &top() const { return heap[0]; }

            void push(const PointType_CMP &point){
                if (heap_size >= cap) return;
                heap[heap_size] = point;
                FloatUp(heap_size);
                heap_size++;
                return;
            }

            int size() const { return heap_size; }

            void clear(){ heap_size = 0; }
        private:
            int heap_size = 0;
            int cap = 0;        
            PointType_CMP * heap;
            void MoveDown(int heap_index){
                int l = heap_index * 2 + 1;
                PointType_CMP tmp = heap[heap_index];
                while (l < heap_size){
                    if (l + 1 < heap_size && heap[l] < heap[l+1]) l++;
                    if (tmp < heap[l]){
                        heap[heap_index] = heap[l];
                        heap_index = l;
                        l = heap_index * 2 + 1;
                    } else break;
                }
                heap[heap_index] = tmp;
                return;
            }
            void FloatUp(int heap_index){
                int ancestor = (heap_index-1)/2;
                PointType_CMP tmp = heap[heap_index];
                while (heap_index > 0){
                    if (heap[ancestor] < tmp){
                        heap[heap_index] = heap[ancestor];
                        heap_index = ancestor;
                        ancestor = (heap_index-1)/2;
                    } else break;
                }
                heap[heap_index] = tmp;
                return;
            }

    };    

    // Shared reader lease excluding async rebuild commits across batched queries.
    class SearchGuard
    {
    public:
        explicit SearchGuard(KD_TREE &tree) : tree_(tree) { tree_.enter_search(); }
        ~SearchGuard() { tree_.leave_search(); }
        SearchGuard(const SearchGuard &) = delete;
        SearchGuard &operator=(const SearchGuard &) = delete;

    private:
        KD_TREE &tree_;
    };

private:
#ifdef LINGTU_IKD_TREE_TESTING
    template <typename>
    friend struct KD_TREE_TEST_ACCESS;
#endif

    class WorkingFlagGuard
    {
    public:
        explicit WorkingFlagGuard(KD_TREE_NODE **slot) noexcept : slot_(slot)
        {
            if (slot_ != nullptr && *slot_ != nullptr)
                (*slot_)->working_flag = true;
        }

        ~WorkingFlagGuard()
        {
            if (slot_ != nullptr && *slot_ != nullptr)
                (*slot_)->working_flag = false;
        }

        WorkingFlagGuard(const WorkingFlagGuard &) = delete;
        WorkingFlagGuard &operator=(const WorkingFlagGuard &) = delete;

    private:
        KD_TREE_NODE **slot_;
    };

    // Multi-thread Tree Rebuild
    std::atomic<bool> termination_flag{false};
    std::atomic<bool> rebuild_flag{false};
    std::thread rebuild_thread;
    std::mutex rebuild_ptr_mutex_lock, working_flag_mutex, search_flag_mutex;
    std::condition_variable rebuild_requested;
    std::mutex mutation_mutex;
    std::condition_variable search_state_changed;
    std::mutex rebuild_logger_mutex_lock;
#ifdef LINGTU_IKD_TREE_TESTING
    mutable std::mutex rebuild_diagnostics_mutex;
    std::condition_variable rebuild_diagnostics_changed;
    RebuildDiagnostics rebuild_diagnostics_state;
    std::mutex rebuild_diagnostic_gate_mutex;
    std::condition_variable rebuild_diagnostic_gate_changed;
    bool rebuild_diagnostic_gate_paused = false;
    std::mutex rebuild_start_gate_mutex;
    std::condition_variable rebuild_start_gate_changed;
    bool rebuild_start_gate_paused = false;
    std::mutex rebuild_flatten_gate_mutex;
    std::condition_variable rebuild_flatten_gate_changed;
    bool rebuild_flatten_gate_paused = false;
    std::mutex test_search_gate_mutex;
    std::condition_variable test_search_gate_changed;
    bool test_search_gate_paused = false;
    std::atomic<int> test_searches_in_flight{0};
    std::atomic<int> test_max_searches_in_flight{0};
#endif
    bool accepting_rebuilds = true;
    OperationQueue<Operation_Logger_Type> Rebuild_Logger;
    PointVector Rebuild_PCL_Storage;
    KD_TREE_NODE **Rebuild_Ptr = nullptr;
    std::atomic<KD_TREE_NODE *> Rebuild_Target{nullptr};
    int search_mutex_counter = 0;
    int search_writers_pending = 0;
    void multi_thread_rebuild();
    void start_thread();
    void stop_thread();
    void quiesce_rebuild_slot(bool shutdown);
#ifdef LINGTU_IKD_TREE_TESTING
    RebuildDiagnostics rebuild_diagnostics() const;
    bool wait_for_rebuild_started(std::uint64_t count, std::chrono::milliseconds timeout);
    bool wait_for_rebuild_completed(std::uint64_t count, std::chrono::milliseconds timeout);
    bool wait_for_rebuild_queued(std::chrono::milliseconds timeout);
    bool wait_for_rebuild_active(std::chrono::milliseconds timeout);
    bool wait_for_rebuild_flattened(std::uint64_t count, std::chrono::milliseconds timeout);
    void set_rebuild_start_gate_paused(bool paused);
    void set_rebuild_diagnostic_gate_paused(bool paused);
    void set_rebuild_flatten_gate_paused(bool paused);
#endif
    void enter_search();
    void leave_search();
    class ExclusiveSearchGuard
    {
    public:
        explicit ExclusiveSearchGuard(KD_TREE &tree) : tree_(tree)
        {
            std::unique_lock<std::mutex> lock(tree_.search_flag_mutex);
            ++tree_.search_writers_pending;
            tree_.search_state_changed.wait(lock, [&] {
                return tree_.search_mutex_counter == 0;
            });
            --tree_.search_writers_pending;
            tree_.search_mutex_counter = -1;
        }
        ~ExclusiveSearchGuard()
        {
            {
                std::lock_guard<std::mutex> lock(tree_.search_flag_mutex);
                tree_.search_mutex_counter = 0;
            }
            tree_.search_state_changed.notify_all();
        }
        ExclusiveSearchGuard(const ExclusiveSearchGuard &) = delete;
        ExclusiveSearchGuard &operator=(const ExclusiveSearchGuard &) = delete;

    private:
        KD_TREE &tree_;
    };
    KD_TREE_NODE *rebuild_target() const noexcept
    {
        return Rebuild_Target.load(std::memory_order_acquire);
    }
    void cancel_rebuild_if_target(KD_TREE_NODE *node);
    void run_operation(KD_TREE_NODE **root, const Operation_Logger_Type &operation);
    // KD Tree Functions and augmented variables
    float delete_criterion_param = 0.5f;
    float balance_criterion_param = 0.7f;
    float downsample_size = 0.2f;
    KD_TREE_NODE * STATIC_ROOT_NODE = nullptr; //  `根节点`的`根`，tree结构依存的基础，仅在build或彻底rebuild时改变之。
    PointVector Downsample_Storage;
    void InitTreeNode(KD_TREE_NODE * root);
    void BuildTree(KD_TREE_NODE ** root, int l, int r, PointVector & Storage);
    void Rebuild(KD_TREE_NODE ** root);
    int Delete_by_range(KD_TREE_NODE ** root, const BoxPointType &boxpoint, bool allow_rebuild, bool is_downsample);
    void Delete_by_point(KD_TREE_NODE ** root, const PointType &point, bool allow_rebuild);
    void Add_by_point(KD_TREE_NODE ** root, const PointType &point, bool allow_rebuild, int father_axis);
    void Add_by_range(KD_TREE_NODE ** root, const BoxPointType &boxpoint, bool allow_rebuild);
    void Search(KD_TREE_NODE * root, int k_nearest, const PointType &point, MANUAL_HEAP &q, double max_dist_sqr);
    void Search_by_range(KD_TREE_NODE *root, const BoxPointType &boxpoint, PointVector &Storage);
    void Search_by_radius(KD_TREE_NODE *root, const PointType &point, float radius, PointVector &Storage);
    bool Criterion_Check(KD_TREE_NODE * root);
    void Push_Down(KD_TREE_NODE * root);
    void Update(KD_TREE_NODE * root); 
    void delete_tree_nodes(KD_TREE_NODE ** root);
    void flatten(KD_TREE_NODE * root, PointVector &Storage);
    bool same_point(const PointType &a, const PointType &b);
    float calc_dist(const PointType &a, const PointType &b);
    float calc_box_dist(KD_TREE_NODE * node, const PointType &point);
    void ClearTree();
    static bool point_cmp_x(const PointType &a, const PointType &b);
    static bool point_cmp_y(const PointType &a, const PointType &b);
    static bool point_cmp_z(const PointType &a, const PointType &b);

public:
    KD_TREE(float delete_param = 0.5, float balance_param = 0.6 , float box_length = 0.2);
    ~KD_TREE();
    KD_TREE(const KD_TREE&) = delete;
    KD_TREE& operator=(const KD_TREE&) = delete;
    KD_TREE(KD_TREE&&) = delete;
    KD_TREE& operator=(KD_TREE&&) = delete;
    void Set_balance_criterion_param(float balance_param);
    void set_downsample_param(float box_length);
    int size();
    int validnum();
    void Build(PointVector point_cloud);
    void Nearest_Search(const PointType &point, int k_nearest, PointVector &Nearest_Points,
                        std::vector<float> &Point_Distance, double max_dist = INFINITY);
    // Caller must hold a live SearchGuard on this tree.
    void Nearest_Search_Guarded(const PointType &point, int k_nearest, PointVector &Nearest_Points,
                                std::vector<float> &Point_Distance, double max_dist = INFINITY);
    void Box_Search(const BoxPointType &Box_of_Point, PointVector &Storage);
    // Caller must hold a live SearchGuard on this tree.
    void Box_Search_Guarded(const BoxPointType &Box_of_Point, PointVector &Storage);
    void Radius_Search(const PointType &point, const float radius, PointVector &Storage);
    int Add_Points(PointVector & PointToAdd, bool downsample_on);
    void Add_Point_Boxes(std::vector<BoxPointType> & BoxPoints);
    void Delete_Points(PointVector & PointToDel);
    int Delete_Point_Boxes(std::vector<BoxPointType> & BoxPoints);
    void Snapshot(PointVector& storage);
    PointVector PCL_Storage;     
    KD_TREE_NODE * Root_Node = nullptr;
};

} // namespace lingtu::ltlio::detail
