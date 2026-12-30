#include "Scancontext.h"
#include <cstdint>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <algorithm>
#include <cmath>
#include <vector>
#include <utility>

// namespace SC2
// {

void coreImportTest (void)
{
    cout << "scancontext lib is successfully imported." << endl;
} // coreImportTest


float rad2deg(float radians)
{
    return radians * 180.0 / M_PI;
}

float deg2rad(float degrees)
{
    return degrees * M_PI / 180.0;
}


float xy2theta( const float & _x, const float & _y )
{
    if ( (_x >= 0) & (_y >= 0)) 
        return (180/M_PI) * atan(_y / _x);

    if ( (_x < 0) & (_y >= 0)) 
        return 180 - ( (180/M_PI) * atan(_y / (-_x)) );

    if ( (_x < 0) & (_y < 0)) 
        return 180 + ( (180/M_PI) * atan(_y / _x) );

    if ( (_x >= 0) & (_y < 0))
        return 360 - ( (180/M_PI) * atan((-_y) / _x) );
} // xy2theta


MatrixXd circshift( MatrixXd &_mat, int _num_shift )
{
    // shift columns to right direction 
    assert(_num_shift >= 0);

    if( _num_shift == 0 )
    {
        MatrixXd shifted_mat( _mat );
        return shifted_mat; // Early return 
    }

    MatrixXd shifted_mat = MatrixXd::Zero( _mat.rows(), _mat.cols() );
    for ( int col_idx = 0; col_idx < _mat.cols(); col_idx++ )
    {
        int new_location = (col_idx + _num_shift) % _mat.cols();
        shifted_mat.col(new_location) = _mat.col(col_idx);
    }

    return shifted_mat;

} // circshift


std::vector<float> eig2stdvec( MatrixXd _eigmat )
{
    std::vector<float> vec( _eigmat.data(), _eigmat.data() + _eigmat.size() );
    return vec;
} // eig2stdvec


double SCManager::distDirectSC ( MatrixXd &_sc1, MatrixXd &_sc2 )
{
    int num_eff_cols = 0; // i.e., to exclude all-nonzero sector
    double sum_sector_similarity = 0;
    for ( int col_idx = 0; col_idx < _sc1.cols(); col_idx++ )
    {
        VectorXd col_sc1 = _sc1.col(col_idx);
        VectorXd col_sc2 = _sc2.col(col_idx);
        
        if( (col_sc1.norm() == 0) | (col_sc2.norm() == 0) )
            continue; // don't count this sector pair. 

        double sector_similarity = col_sc1.dot(col_sc2) / (col_sc1.norm() * col_sc2.norm());

        sum_sector_similarity = sum_sector_similarity + sector_similarity;
        num_eff_cols = num_eff_cols + 1;
    }

    // 存在除零风险
    if (num_eff_cols == 0)
    {
        return 1.0;
    }
    
    double sc_sim = sum_sector_similarity / num_eff_cols;
    return 1.0 - sc_sim;

} // distDirectSC


int SCManager::fastAlignUsingVkey( MatrixXd & _vkey1, MatrixXd & _vkey2)
{
    int argmin_vkey_shift = 0;
    double min_veky_diff_norm = 10000000;
    for ( int shift_idx = 0; shift_idx < _vkey1.cols(); shift_idx++ )
    {
        MatrixXd vkey2_shifted = circshift(_vkey2, shift_idx);

        MatrixXd vkey_diff = _vkey1 - vkey2_shifted;

        double cur_diff_norm = vkey_diff.norm();
        if( cur_diff_norm < min_veky_diff_norm )
        {
            argmin_vkey_shift = shift_idx;
            min_veky_diff_norm = cur_diff_norm;
        }
    }

    return argmin_vkey_shift;

} // fastAlignUsingVkey


std::pair<double, int> SCManager::distanceBtnScanContext( MatrixXd &_sc1, MatrixXd &_sc2 )
{
    // 1. fast align using variant key (not in original IROS18)
    MatrixXd vkey_sc1 = makeSectorkeyFromScancontext( _sc1 );
    MatrixXd vkey_sc2 = makeSectorkeyFromScancontext( _sc2 );
    int argmin_vkey_shift = fastAlignUsingVkey( vkey_sc1, vkey_sc2 );

    const int SEARCH_RADIUS = round( 0.5 * SEARCH_RATIO * _sc1.cols() ); // a half of search range 
    std::vector<int> shift_idx_search_space { argmin_vkey_shift };
    for ( int ii = 1; ii < SEARCH_RADIUS + 1; ii++ )
    {
        shift_idx_search_space.push_back( (argmin_vkey_shift + ii + _sc1.cols()) % _sc1.cols() );
        shift_idx_search_space.push_back( (argmin_vkey_shift - ii + _sc1.cols()) % _sc1.cols() );
    }
    std::sort(shift_idx_search_space.begin(), shift_idx_search_space.end());

    // 2. fast columnwise diff 
    int argmin_shift = 0;
    double min_sc_dist = 10000000;
    for ( int num_shift: shift_idx_search_space )
    {
        MatrixXd sc2_shifted = circshift(_sc2, num_shift);
        double cur_sc_dist = distDirectSC( _sc1, sc2_shifted );
        if( cur_sc_dist < min_sc_dist )
        {
            argmin_shift = num_shift;
            min_sc_dist = cur_sc_dist;
        }
    }

    return make_pair(min_sc_dist, argmin_shift);

} // distanceBtnScanContext


MatrixXd SCManager::makeScancontext( const pcl::PointCloud<SCPointType> & _scan_down )
{
    // TicTocV2 t_making_desc;

    int num_pts_scan_down = _scan_down.points.size();

    // main
    const int NO_POINT = -1000;
    MatrixXd desc = NO_POINT * MatrixXd::Ones(PC_NUM_RING, PC_NUM_SECTOR);

    SCPointType pt;
    float azim_angle, azim_range; // wihtin 2d plane
    int ring_idx, sctor_idx;
    for (int pt_idx = 0; pt_idx < num_pts_scan_down; pt_idx++)
    {
        const auto& point = _scan_down.points[pt_idx];
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
            (point.x == 0 && point.y == 0))
            continue;  // No valid polar bin for this return.
        pt.x = point.x;
        pt.y = point.y;
        pt.z = point.z + LIDAR_HEIGHT; // naive adding is ok (all points should be > 0).

        // xyz to ring, sector
        azim_range = sqrt(pt.x * pt.x + pt.y * pt.y);
        azim_angle = xy2theta(pt.x, pt.y);

        // if range is out of roi, pass
        if( azim_range > PC_MAX_RADIUS )
            continue;

        ring_idx = std::max( std::min( PC_NUM_RING, int(ceil( (azim_range / PC_MAX_RADIUS) * PC_NUM_RING )) ), 1 );
        sctor_idx = std::max( std::min( PC_NUM_SECTOR, int(ceil( (azim_angle / 360.0) * PC_NUM_SECTOR )) ), 1 );

        // taking maximum z 
        if ( desc(ring_idx-1, sctor_idx-1) < pt.z ) // -1 means cpp starts from 0
            desc(ring_idx-1, sctor_idx-1) = pt.z; // update for taking maximum value at that bin
    }

    // reset no points to zero (for cosine dist later)
    for ( int row_idx = 0; row_idx < desc.rows(); row_idx++ )
        for ( int col_idx = 0; col_idx < desc.cols(); col_idx++ )
            if( desc(row_idx, col_idx) == NO_POINT )
                desc(row_idx, col_idx) = 0;

    // t_making_desc.toc("PolarContext making");

    return desc;
} // SCManager::makeScancontext


MatrixXd SCManager::makeRingkeyFromScancontext( Eigen::MatrixXd &_desc )
{
    /* 
     * summary: rowwise mean vector
    */
    Eigen::MatrixXd invariant_key(_desc.rows(), 1);
    for ( int row_idx = 0; row_idx < _desc.rows(); row_idx++ )
    {
        Eigen::MatrixXd curr_row = _desc.row(row_idx);
        invariant_key(row_idx, 0) = curr_row.mean();
    }

    return invariant_key;
} // SCManager::makeRingkeyFromScancontext


MatrixXd SCManager::makeSectorkeyFromScancontext( Eigen::MatrixXd &_desc )
{
    /* 
     * summary: columnwise mean vector
    */
    Eigen::MatrixXd variant_key(1, _desc.cols());
    for ( int col_idx = 0; col_idx < _desc.cols(); col_idx++ )
    {
        Eigen::MatrixXd curr_col = _desc.col(col_idx);
        variant_key(0, col_idx) = curr_col.mean();
    }

    return variant_key;
} // SCManager::makeSectorkeyFromScancontext


const Eigen::MatrixXd& SCManager::getConstRefRecentSCD(void)
{
    return polarcontexts_.back();
}


void SCManager::saveScancontextAndKeys( Eigen::MatrixXd _scd )
{
    Eigen::MatrixXd ringkey = makeRingkeyFromScancontext( _scd );
    Eigen::MatrixXd sectorkey = makeSectorkeyFromScancontext( _scd );
    std::vector<float> polarcontext_invkey_vec = eig2stdvec( ringkey );

    polarcontexts_.push_back( _scd ); 
    polarcontext_invkeys_.push_back( ringkey );
    polarcontext_vkeys_.push_back( sectorkey );
    polarcontext_invkeys_mat_.push_back( polarcontext_invkey_vec );
} // SCManager::makeAndSaveScancontextAndKeys

void SCManager::makeAndSaveScancontextAndKeys( const pcl::PointCloud<SCPointType> & _scan_down )
{
    Eigen::MatrixXd sc = makeScancontext(_scan_down); // v1 
    Eigen::MatrixXd ringkey = makeRingkeyFromScancontext( sc );
    Eigen::MatrixXd sectorkey = makeSectorkeyFromScancontext( sc );
    std::vector<float> polarcontext_invkey_vec = eig2stdvec( ringkey );

    polarcontexts_.push_back( sc ); 
    polarcontext_invkeys_.push_back( ringkey );
    polarcontext_vkeys_.push_back( sectorkey );
    polarcontext_invkeys_mat_.push_back( polarcontext_invkey_vec );
} // SCManager::makeAndSaveScancontextAndKeys

void SCManager::setSCdistThres(double _new_thres)
{
    SC_DIST_THRES = _new_thres;
} // SCManager::setThres

void SCManager::setMaximumRadius(double _max_r)
{
    PC_MAX_RADIUS = _max_r;
} // SCManager::setMaximumRadius

std::pair<int, float> SCManager::detectLoopClosureIDBetweenSession (std::vector<float>& _curr_key, Eigen::MatrixXd& _curr_desc)
{
    int loop_id { -1 }; // init with -1, -1 means no loop (== LeGO-LOAM's variable "closestHistoryFrameID")

    auto& curr_key = _curr_key;
    auto& curr_desc = _curr_desc; // current observation (query)

    // step 0: if first, construct the tree in batch
    if( ! is_tree_batch_made ) // run only once
    {
        polarcontext_invkeys_to_search_.clear();
        polarcontext_invkeys_to_search_.assign( polarcontext_invkeys_mat_.begin(), polarcontext_invkeys_mat_.end() ) ;

        polarcontext_tree_batch_.reset(); 
        polarcontext_tree_batch_ = std::make_unique<InvKeyTree>(PC_NUM_RING /* dim */, polarcontext_invkeys_to_search_, 10 /* max leaf */ );

        is_tree_batch_made = true; // for running this block only once
    }
        
    double min_dist = 10000000; // init with somthing large
    int nn_align = 0;
    int nn_idx = 0;

    // step 1: knn search
    std::vector<size_t> candidate_indexes( NUM_CANDIDATES_FROM_TREE ); 
    std::vector<float> out_dists_sqr( NUM_CANDIDATES_FROM_TREE );

    nanoflann::KNNResultSet<float> knnsearch_result( NUM_CANDIDATES_FROM_TREE );
    knnsearch_result.init( &candidate_indexes[0], &out_dists_sqr[0] );
    polarcontext_tree_batch_->index->findNeighbors( knnsearch_result, &curr_key[0] /* query */, nanoflann::SearchParams(10) ); // error here

    // step 2: pairwise distance (find optimal columnwise best-fit using cosine distance)
    // TicTocV2 t_calc_dist;
    for ( int candidate_iter_idx = 0; candidate_iter_idx < NUM_CANDIDATES_FROM_TREE; candidate_iter_idx++ )
    {
        MatrixXd polarcontext_candidate = polarcontexts_[ candidate_indexes[candidate_iter_idx] ];
        std::pair<double, int> sc_dist_result = distanceBtnScanContext( curr_desc, polarcontext_candidate ); 
        
        double candidate_dist = sc_dist_result.first;
        int candidate_align = sc_dist_result.second;

        if( candidate_dist < min_dist )
        {
            min_dist = candidate_dist;
            nn_align = candidate_align;

            nn_idx = candidate_indexes[candidate_iter_idx];
        }
    }
    // t_calc_dist.toc("Distance calc");

    // step 3: similarity threshold
    if( min_dist < SC_DIST_THRES )
        loop_id = nn_idx; 

    // To do: return also nn_align (i.e., yaw diff)
    float yaw_diff_rad = deg2rad(nn_align * PC_UNIT_SECTORANGLE);
    std::pair<int, float> result {loop_id, yaw_diff_rad};

    return result;

} // SCManager::detectLoopClosureIDBetweenSession

std::pair<int, float> SCManager::detectLoopClosureID ( void )
{
    int loop_id { -1 }; // init with -1, -1 means no loop (== LeGO-LOAM's variable "closestHistoryFrameID")

    auto curr_key = polarcontext_invkeys_mat_.back(); // current observation (query)
    auto curr_desc = polarcontexts_.back(); // current observation (query)

    /* 
     * step 1: candidates from ringkey tree_
     */
    if( (int)polarcontext_invkeys_mat_.size() < NUM_EXCLUDE_RECENT + 1)
    {
        std::pair<int, float> result {loop_id, 0.0};
        return result; // Early return 
    }

    // tree_ reconstruction (not mandatory to make everytime)
    if( tree_making_period_conter % TREE_MAKING_PERIOD_ == 0) // to save computation cost
    {
        // TicTocV2 t_tree_construction;

        polarcontext_invkeys_to_search_.clear();
        polarcontext_invkeys_to_search_.assign( polarcontext_invkeys_mat_.begin(), polarcontext_invkeys_mat_.end() - NUM_EXCLUDE_RECENT ) ;

        polarcontext_tree_.reset(); 
        polarcontext_tree_ = std::make_unique<InvKeyTree>(PC_NUM_RING /* dim */, polarcontext_invkeys_to_search_, 10 /* max leaf */ );
        // tree_ptr_->index->buildIndex(); // inernally called in the constructor of InvKeyTree (for detail, refer the nanoflann and KDtreeVectorOfVectorsAdaptor)
        // t_tree_construction.toc("Tree construction");
    }
    tree_making_period_conter = tree_making_period_conter + 1;
        
    double min_dist = 10000000; // init with somthing large
    int nn_align = 0;
    int nn_idx = 0;

    // knn search
    std::vector<size_t> candidate_indexes( NUM_CANDIDATES_FROM_TREE ); 
    std::vector<float> out_dists_sqr( NUM_CANDIDATES_FROM_TREE );

    // TicTocV2 t_tree_search;
    nanoflann::KNNResultSet<float> knnsearch_result( NUM_CANDIDATES_FROM_TREE );
    knnsearch_result.init( &candidate_indexes[0], &out_dists_sqr[0] );
    polarcontext_tree_->index->findNeighbors( knnsearch_result, &curr_key[0] /* query */, nanoflann::SearchParams(10) ); 
    // t_tree_search.toc("Tree search");

    /* 
     *  step 2: pairwise distance (find optimal columnwise best-fit using cosine distance)
     */
    // TicTocV2 t_calc_dist;   
    for ( int candidate_iter_idx = 0; candidate_iter_idx < NUM_CANDIDATES_FROM_TREE; candidate_iter_idx++ )
    {
        MatrixXd polarcontext_candidate = polarcontexts_[ candidate_indexes[candidate_iter_idx] ];
        std::pair<double, int> sc_dist_result = distanceBtnScanContext( curr_desc, polarcontext_candidate ); 
        
        double candidate_dist = sc_dist_result.first;
        int candidate_align = sc_dist_result.second;

        if( candidate_dist < min_dist )
        {
            min_dist = candidate_dist;
            nn_align = candidate_align;

            nn_idx = candidate_indexes[candidate_iter_idx];
        }
    }
    // t_calc_dist.toc("Distance calc");

    /* 
     * loop threshold check
     */
    if( min_dist < SC_DIST_THRES )
    {
        loop_id = nn_idx; 
    
        // std::cout.precision(3); 
        // cout << "[Loop found] Nearest distance: " << min_dist << " btn " << polarcontexts_.size()-1 << " and " << nn_idx << "." << endl;
        // cout << "[Loop found] yaw diff: " << nn_align * PC_UNIT_SECTORANGLE << " deg." << endl;
    }
    else
    {
        // std::cout.precision(3); 
        // cout << "[Not loop] Nearest distance: " << min_dist << " btn " << polarcontexts_.size()-1 << " and " << nn_idx << "." << endl;
        // cout << "[Not loop] yaw diff: " << nn_align * PC_UNIT_SECTORANGLE << " deg." << endl;
    }

    // To do: return also nn_align (i.e., yaw diff)
    float yaw_diff_rad = deg2rad(nn_align * PC_UNIT_SECTORANGLE);
    std::pair<int, float> result {loop_id, yaw_diff_rad};

    return result;

} // SCManager::detectLoopClosureID

std::pair<int, float> SCManager::detectLoopClosureIDGivenScan ( const pcl::PointCloud<SCPointType> & _scan_down  )
{
    int loop_id { -1 }; // init with -1, -1 means no loop (== LeGO-LOAM's variable "closestHistoryFrameID")

    Eigen::MatrixXd curr_desc = makeScancontext(_scan_down); // current observation (query)
    Eigen::MatrixXd ringkey = makeRingkeyFromScancontext( curr_desc );
    std::vector<float> curr_key = eig2stdvec( ringkey ); // current observation (query)

    /* 
     * step 1: candidates from ringkey tree_
     */
    if( (int)polarcontext_invkeys_mat_.size() < NUM_EXCLUDE_RECENT + 1)
    {
        std::pair<int, float> result {loop_id, 0.0};
        return result; // Early return 
    }

    // tree_ reconstruction (not mandatory to make everytime)
    if( tree_making_period_conter % TREE_MAKING_PERIOD_ == 0) // to save computation cost
    {
        // TicTocV2 t_tree_construction;

        polarcontext_invkeys_to_search_.clear();
        polarcontext_invkeys_to_search_.assign( polarcontext_invkeys_mat_.begin(), polarcontext_invkeys_mat_.end() - NUM_EXCLUDE_RECENT ) ;

        polarcontext_tree_.reset(); 
        polarcontext_tree_ = std::make_unique<InvKeyTree>(PC_NUM_RING /* dim */, polarcontext_invkeys_to_search_, 10 /* max leaf */ );
        // tree_ptr_->index->buildIndex(); // inernally called in the constructor of InvKeyTree (for detail, refer the nanoflann and KDtreeVectorOfVectorsAdaptor)
        // t_tree_construction.toc("Tree construction");
    }
    tree_making_period_conter = tree_making_period_conter + 1;
        
    double min_dist = 10000000; // init with somthing large
    int nn_align = 0;
    int nn_idx = 0;

    // knn search
    std::vector<size_t> candidate_indexes( NUM_CANDIDATES_FROM_TREE ); 
    std::vector<float> out_dists_sqr( NUM_CANDIDATES_FROM_TREE );

    // TicTocV2 t_tree_search;
    nanoflann::KNNResultSet<float> knnsearch_result( NUM_CANDIDATES_FROM_TREE );
    knnsearch_result.init( &candidate_indexes[0], &out_dists_sqr[0] );
    polarcontext_tree_->index->findNeighbors( knnsearch_result, &curr_key[0] /* query */, nanoflann::SearchParams(10) ); 
    // t_tree_search.toc("Tree search");

    /* 
     *  step 2: pairwise distance (find optimal columnwise best-fit using cosine distance)
     */
    // TicTocV2 t_calc_dist;   
    for ( int candidate_iter_idx = 0; candidate_iter_idx < NUM_CANDIDATES_FROM_TREE; candidate_iter_idx++ )
    {
        MatrixXd polarcontext_candidate = polarcontexts_[ candidate_indexes[candidate_iter_idx] ];
        std::pair<double, int> sc_dist_result = distanceBtnScanContext( curr_desc, polarcontext_candidate ); 
        
        double candidate_dist = sc_dist_result.first;
        int candidate_align = sc_dist_result.second;

        if( candidate_dist < min_dist )
        {
            min_dist = candidate_dist;
            nn_align = candidate_align;

            nn_idx = candidate_indexes[candidate_iter_idx];
        }
    }
    // t_calc_dist.toc("Distance calc");

    /* 
     * loop threshold check
     */
    if( min_dist < SC_DIST_THRES )
    {
        loop_id = nn_idx; 
    
        // std::cout.precision(3); 
        // cout << "[Loop found] Nearest distance: " << min_dist << " btn " << polarcontexts_.size()-1 << " and " << nn_idx << "." << endl;
        // cout << "[Loop found] yaw diff: " << nn_align * PC_UNIT_SECTORANGLE << " deg." << endl;
    }
    else
    {
        // std::cout.precision(3); 
        // cout << "[Not loop] Nearest distance: " << min_dist << " btn " << polarcontexts_.size()-1 << " and " << nn_idx << "." << endl;
        // cout << "[Not loop] yaw diff: " << nn_align * PC_UNIT_SECTORANGLE << " deg." << endl;
    }

    // To do: return also nn_align (i.e., yaw diff)
    float yaw_diff_rad = deg2rad(nn_align * PC_UNIT_SECTORANGLE);
    std::pair<int, float> result {loop_id, yaw_diff_rad};

    return result;

} // SCManager::detectLoopClosureIDGivenScan



void SCManager::buildSearchTree()
{
    if (polarcontext_invkeys_mat_.empty()) {
        throw std::runtime_error(
            "Scan Context database is empty");
    }

    polarcontext_invkeys_to_search_ =
        polarcontext_invkeys_mat_;

    polarcontext_tree_ = std::make_unique<InvKeyTree>(
        PC_NUM_RING,
        polarcontext_invkeys_to_search_,
        10);
}


std::pair<int, float> SCManager::QueryClosestKeyframeID(
    const pcl::PointCloud<SCPointType>& cloud)
{
    if (!polarcontext_tree_) {
        return {-1, 0.0f};
    }

    Eigen::MatrixXd curr_desc = makeScancontext(cloud);
    Eigen::MatrixXd ringkey =
        makeRingkeyFromScancontext(curr_desc);

    std::vector<float> curr_key = eig2stdvec(ringkey);

    const size_t k = std::min(
        static_cast<size_t>(NUM_CANDIDATES_FROM_TREE),
        polarcontexts_.size());

    if (k == 0) {
        return {-1, 0.0f};
    }

    std::vector<size_t> candidate_indexes(k);
    std::vector<float> out_dists_sqr(k);

    nanoflann::KNNResultSet<float> result_set(k);
    result_set.init(
        candidate_indexes.data(),
        out_dists_sqr.data());

    polarcontext_tree_->index->findNeighbors(
        result_set,
        curr_key.data(),
        nanoflann::SearchParams(10));

    double min_dist = std::numeric_limits<double>::infinity();
    int best_idx = -1;
    int best_align = 0;

    for (size_t i = 0; i < result_set.size(); ++i)
    {
        const size_t idx = candidate_indexes[i];

        Eigen::MatrixXd candidate_desc =
            polarcontexts_[idx];

        auto result = distanceBtnScanContext(
            curr_desc, candidate_desc);

        if (std::isfinite(result.first) &&
            result.first < min_dist)
        {
            min_dist = result.first;
            best_idx = static_cast<int>(idx);
            best_align = result.second;
        }
    }

    // std::cout << "min_dist: " << min_dist << std::endl;

    // LOC_INFO(
    //     "SC query: best_idx={}, min_dist={:.4f}",
    //     best_idx, min_dist);

    // 对于纯候选检索，可以选择不在这里过滤阈值
    if (best_idx == -1) {
        return {-1, 0.0f};
    }

    float yaw_diff_rad =
        deg2rad(best_align * PC_UNIT_SECTORANGLE);

    return {best_idx, yaw_diff_rad};
}


std::vector<std::pair<int, float>>
SCManager::QueryTopkKeyframeIDs(
    const pcl::PointCloud<SCPointType>& cloud,
    std::size_t top_k)
{
    std::vector<std::pair<int, float>> results;

    if (!polarcontext_tree_ || top_k == 0) {
        return results;
    }

    Eigen::MatrixXd curr_desc = makeScancontext(cloud);

    Eigen::MatrixXd ringkey =
        makeRingkeyFromScancontext(curr_desc);

    std::vector<float> curr_key = eig2stdvec(ringkey);

    // 第一阶段：RingKey KNN 粗检索
    // const std::size_t k = std::min(
    //     static_cast<std::size_t>(NUM_CANDIDATES_FROM_TREE),
    //     polarcontexts_.size());
    const std::size_t k = polarcontexts_.size();  // 临时替换，使用全库检索，避免 Ring Key KD-Tree 的候选召回不足

    if (k == 0) {
        return results;
    }

    std::vector<size_t> candidate_indexes(k);
    std::vector<float> out_dists_sqr(k);

    nanoflann::KNNResultSet<float> result_set(k);
    result_set.init(
        candidate_indexes.data(),
        out_dists_sqr.data());

    polarcontext_tree_->index->findNeighbors(
        result_set,
        curr_key.data(),
        nanoflann::SearchParams(10));

    ////////////////////  临时测试  ////////////////////
    // constexpr std::size_t debug_index = 2382;
    // bool found = false;
    // for (std::size_t i = 0; i < result_set.size(); ++i)
    // {
    //     if (candidate_indexes[i] == debug_index)
    //     {
    //         std::cout
    //             << "[SC DEBUG] index=" << debug_index
    //             << ", RingKey rank=" << i + 1
    //             << ", RingKey dist_sq=" << out_dists_sqr[i]
    //             << std::endl;

    //         found = true;
    //         break;
    //     }
    // }
    // if (!found)
    // {
    //     std::cout
    //         << "[SC DEBUG] index 2382 not found in KD-Tree"
    //         << std::endl;
    // }
    ////////////////////////////////////////////////////////////

    // 保存候选的 SC 距离和 yaw
    struct Candidate
    {
        int idx;
        double dist;
        float yaw;
    };

    std::vector<Candidate> candidates;
    candidates.reserve(result_set.size());

    // 第二阶段：计算完整 Scan Context 距离
    for (std::size_t i = 0; i < result_set.size(); ++i)
    {
        const std::size_t idx = candidate_indexes[i];

        if (idx >= polarcontexts_.size()) {
            continue;
        }

        // const auto& candidate_desc = polarcontexts_[idx];
        Eigen::MatrixXd candidate_desc = polarcontexts_[idx];

        auto result = distanceBtnScanContext(
            curr_desc, candidate_desc);

        if (!std::isfinite(result.first)) {
            continue;
        }

        const float yaw_diff_rad =
            deg2rad(result.second * PC_UNIT_SECTORANGLE);

        candidates.push_back({
            static_cast<int>(idx),
            result.first,
            yaw_diff_rad
        });
    }

    // 第三阶段：按 SC 距离从小到大排序
    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const Candidate& a, const Candidate& b)
        {
            return a.dist < b.dist;
        });

    // 第四阶段：取前 top_k 个
    const std::size_t count =
        std::min(top_k, candidates.size());

    results.reserve(count);

    for (std::size_t i = 0; i < count; ++i)
    {
        results.emplace_back(
            candidates[i].idx,
            candidates[i].yaw);

        // LOC_INFO(
        //     "SC candidate rank={}, idx={}, dist={:.6f}, yaw={:.4f} rad",
        //     i + 1,
        //     candidates[i].idx,
        //     candidates[i].dist,
        //     candidates[i].yaw);
    }

    return results;
}




bool SCManager::SaveDatabase(const std::string& file_path) const
{
    std::ofstream ofs(file_path, std::ios::binary);

    if (!ofs)
        return false;

    constexpr std::uint32_t MAGIC = 0x53434442;
    constexpr std::uint32_t VERSION = 1;

    const std::uint32_t rings = PC_NUM_RING;
    const std::uint32_t sectors = PC_NUM_SECTOR;
    const double max_radius = PC_MAX_RADIUS;

    const std::uint64_t count =
        static_cast<std::uint64_t>(polarcontexts_.size());

    auto write = [&ofs](const auto& value)
    {
        ofs.write(
            reinterpret_cast<const char*>(&value),
            sizeof(value));
    };

    write(MAGIC);
    write(VERSION);
    write(rings);
    write(sectors);
    write(max_radius);
    write(count);

    for (const auto& sc : polarcontexts_)
    {
        if (sc.rows() != PC_NUM_RING ||
            sc.cols() != PC_NUM_SECTOR)
        {
            return false;
        }
        ofs.write(
            reinterpret_cast<const char*>(sc.data()),
            sizeof(double) * sc.size());
        if (!ofs)
            return false;
    }

    ofs.flush();
    return ofs.good();
}


bool SCManager::LoadDatabase(const std::string& file_path)
{
    std::ifstream ifs(file_path, std::ios::binary);

    if (!ifs)
        return false;

    constexpr std::uint32_t MAGIC = 0x53434442;
    constexpr std::uint32_t VERSION = 1;

    std::uint32_t magic = 0;
    std::uint32_t version = 0;
    std::uint32_t rings = 0;
    std::uint32_t sectors = 0;
    double max_radius = 0.0;
    std::uint64_t count = 0;

    auto read = [&ifs](auto& value) -> bool
    {
        return static_cast<bool>(ifs.read(
            reinterpret_cast<char*>(&value),
            sizeof(value)));
    };

    if (!read(magic) ||
        !read(version) ||
        !read(rings) ||
        !read(sectors) ||
        !read(max_radius) ||
        !read(count))
    {
        return false;
    }

    if (magic != MAGIC ||
        version != VERSION ||
        rings != static_cast<std::uint32_t>(PC_NUM_RING) ||
        sectors != static_cast<std::uint32_t>(PC_NUM_SECTOR) ||
        !std::isfinite(max_radius) ||
        std::abs(max_radius - PC_MAX_RADIUS) > 1e-9 ||
        count > 1000000)
    {
        return false;
    }

    // 先加载到临时对象，防止文件损坏时破坏原数据库
    SCManager loaded;
    loaded.PC_MAX_RADIUS = PC_MAX_RADIUS;
    loaded.SC_DIST_THRES = SC_DIST_THRES;

    for (std::uint64_t i = 0; i < count; ++i)
    {
        Eigen::MatrixXd sc(PC_NUM_RING, PC_NUM_SECTOR);

        if (!ifs.read(
                reinterpret_cast<char*>(sc.data()),
                sizeof(double) * sc.size()))
        {
            return false;
        }

        if (!sc.allFinite())
            return false;

        // 使用现有函数恢复描述子和各种 Key
        loaded.saveScancontextAndKeys(std::move(sc));
    }

    // 只有全部加载成功才替换数据库
    polarcontexts_ = std::move(loaded.polarcontexts_);
    polarcontext_invkeys_ =
        std::move(loaded.polarcontext_invkeys_);
    polarcontext_vkeys_ =
        std::move(loaded.polarcontext_vkeys_);
    polarcontext_invkeys_mat_ =
        std::move(loaded.polarcontext_invkeys_mat_);

    // 原 KD-Tree 不能继续使用
    polarcontext_tree_.reset();
    polarcontext_tree_batch_.reset();
    polarcontext_invkeys_to_search_.clear();

    is_tree_batch_made = false;
    tree_making_period_conter = 0;

    return true;
}

// } // namespace SC2