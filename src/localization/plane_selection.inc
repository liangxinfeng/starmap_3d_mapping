float CalculatePlaneAngel(Eigen::Vector3f plane_normal_i,
                          Eigen::Vector3f plane_normal_j) {
  float plane_normal_i_dot_plane_normal_j = plane_normal_i.dot(plane_normal_j);
  float cos_theta = plane_normal_i_dot_plane_normal_j /
                    ((plane_normal_i.norm()) * (plane_normal_j.norm()));
  float theta = 180 * acos(std::clamp(cos_theta, -1.0f, 1.0f)) / M_PI;
  return theta;
}

//计算两个平面的位置距离
float CalculatePlaneDistance(Eigen::Vector3f plane_center_i,
                             Eigen::Vector3f plane_center_j,
                             Eigen::Vector3f plane_normal_j) {
  float plane_a = plane_normal_j[0];
  float plane_b = plane_normal_j[1];
  float plane_c = plane_normal_j[2];
  float plane_d = -(plane_a * plane_center_j[0] + plane_b * plane_center_j[1] +
                    plane_c * plane_center_j[2]);
  float distance =
      fabs(plane_a * plane_center_i[0] + plane_b * plane_center_i[1] +
           plane_c * plane_center_i[2] + plane_d) /
      sqrt(pow(plane_a, 2) + pow(plane_b, 2) + pow(plane_c, 2));
  return distance;
}

//筛选地图的平面特征，减少平面数量，从而减少计算量
void SelectMapPlane(
    std::vector<std::shared_ptr<OctreePlane>> &octree_planes,
    std::vector<std::shared_ptr<OctreePlane>> &octree_planes_select,
    std::vector<std::vector<int>> &octree_planes_select_index,
    std::vector<PlaneSelectRule> &plane_select_rules) {
  octree_planes_select_index = std::vector<std::vector<int>>(
      plane_select_rules.size(), std::vector<int>());
  //按平面的大小进行排序
  for (int i = 0; i < octree_planes.size(); i++) {
    for (int j = 0; j < octree_planes.size(); j++) {
      if (j > i) {
        if (octree_planes[i]->plane_area < octree_planes[j]->plane_area) {
          std::shared_ptr<OctreePlane> octree_plane = octree_planes[i];
          octree_planes[i] = octree_planes[j];
          octree_planes[j] = octree_plane;
        }
      }
    }
  }
  for (int i = 0; i < octree_planes.size(); i++) {
    (octree_planes[i]->plane_normal).normalize();
    Eigen::Vector3f np_normal = Eigen::Vector3f(0.0, 0.0, 1.0);
    Eigen::Vector3f plane_normal = octree_planes[i]->plane_normal;
    float plane_angel = CalculatePlaneAngel(np_normal, plane_normal);
    for (int j = 0; j < plane_select_rules.size(); j++) {
      if (octree_planes[i]->plane_area >= plane_select_rules[j].min_area &&
          plane_angel >= plane_select_rules[j].min_angle &&
          plane_angel <= plane_select_rules[j].max_angle) {
        if (octree_planes_select_index[j].size() <
            plane_select_rules[j].max_number) {
          octree_planes_select_index[j].push_back(octree_planes_select.size());
          octree_planes_select.push_back(octree_planes[i]);
          break;
        }
      }
    }
  }
  
  for (int i = 0; i < octree_planes_select_index.size(); i++) {
    
    for (int j = 0; j < octree_planes_select_index[i].size(); j++) {
      
    }
  }
  
}

//筛选当前帧的平面特征，减少平面数量，从而减少计算量
void SelectScanPlane(
    std::vector<std::shared_ptr<OctreePlane>> &octree_planes,
    std::vector<std::shared_ptr<OctreePlane>> &octree_planes_select,
    std::vector<std::vector<int>> &octree_planes_select_index,
    std::vector<PlaneSelectRule> &plane_select_rules) {
  octree_planes_select_index = std::vector<std::vector<int>>(
      plane_select_rules.size(), std::vector<int>());
  //按平面的大小进行排序
  for (int i = 0; i < octree_planes.size(); i++) {
    for (int j = 0; j < octree_planes.size(); j++) {
      if (j > i) {
        if (octree_planes[i]->plane_area < octree_planes[j]->plane_area) {
          std::shared_ptr<OctreePlane> octree_plane = octree_planes[i];
          octree_planes[i] = octree_planes[j];
          octree_planes[j] = octree_plane;
        }
      }
    }
  }
  std::vector<std::vector<int>> octree_planes_select_index_temp(
      octree_planes_select_index.size(), std::vector<int>());
  for (int i = 0; i < octree_planes.size(); i++) {
    (octree_planes[i]->plane_normal).normalize();
    Eigen::Vector3f up_normal = Eigen::Vector3f(0.0, 0.0, 1.0);
    Eigen::Vector3f plane_normal = octree_planes[i]->plane_normal;
    float plane_angel = CalculatePlaneAngel(up_normal, plane_normal);
    for (int j = 0; j < plane_select_rules.size(); j++) {
      if (octree_planes[i]->plane_area >= plane_select_rules[j].min_area &&
          plane_angel >= plane_select_rules[j].min_angle &&
          plane_angel <= plane_select_rules[j].max_angle) {
        octree_planes_select_index_temp[j].push_back(i);
      }
    }
  }
  for (int i = 0; i < octree_planes_select_index_temp.size(); i++) {
    if (octree_planes_select_index_temp[i].size() <=
        plane_select_rules[i].max_number) {
      for (int j = 0; j < octree_planes_select_index_temp[i].size(); j++) {
        octree_planes_select_index[i].push_back(octree_planes_select.size());
        octree_planes_select.push_back(
            octree_planes[octree_planes_select_index_temp[i][j]]);
      }
    } else {
      //平面比较多的情况下，一个角度范围内只保留几个比较大的平面
      int angle_resolution = 360.0 / plane_select_rules[i].max_number;
      std::vector<std::vector<int>> octree_planes_angle_index(
          plane_select_rules[i].max_number, std::vector<int>());
      std::vector<std::vector<bool>> octree_planes_angle_index_selected(
          plane_select_rules[i].max_number, std::vector<bool>());
      for (int j = 0; j < octree_planes_select_index_temp[i].size(); j++) {
        float plane_angel =
            atan2(octree_planes[octree_planes_select_index_temp[i][j]]
                      ->plane_normal[1],
                  octree_planes[octree_planes_select_index_temp[i][j]]
                      ->plane_normal[0]);
        if (plane_angel < 0) {
          plane_angel = plane_angel + 2 * M_PI;
        }
        plane_angel = 180.0 * plane_angel / M_PI;
        int plane_index = plane_angel / angle_resolution;
        if (plane_index >= 0 &&
            plane_index < plane_select_rules[i].max_number) {
          octree_planes_angle_index[plane_index].push_back(
              octree_planes_select_index_temp[i][j]);
          octree_planes_angle_index_selected[plane_index].push_back(false);
        }
      }

      int select_depth = 0;
      while (octree_planes_select_index[i].size() <
             plane_select_rules[i].max_number) {
        int biggest_select = -1;
        int biggest_index = -1;
        int biggest_area = 0;
        for (int j = 0; j < octree_planes_angle_index.size(); j++) {
          if (octree_planes_angle_index[j].size() > select_depth) {
            if (octree_planes_angle_index_selected[j][select_depth] == false) {
              if (octree_planes[octree_planes_angle_index[j][select_depth]]
                      ->plane_area > biggest_area) {
                biggest_select = j;
                biggest_index = octree_planes_angle_index[j][select_depth];
                biggest_area =
                    octree_planes[octree_planes_angle_index[j][select_depth]]
                        ->plane_area;
              }
            }
          }
        }
        if (biggest_index >= 0) {
          octree_planes_select_index[i].push_back(octree_planes_select.size());
          octree_planes_select.push_back(octree_planes[biggest_index]);
          octree_planes_angle_index_selected[biggest_select][select_depth] =
              true;
        } else {
          select_depth++;
        }
      }
    }
  }
  
  for (int i = 0; i < octree_planes_select_index.size(); i++) {
    
    for (int j = 0; j < octree_planes_select_index[i].size(); j++) {
      
    }
  }
  
}

