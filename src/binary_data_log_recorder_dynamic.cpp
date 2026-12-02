#include "binary_data_log.h"

#include "slam_log_reporter.h"
#include "slam_operations.h"

#include "array"

namespace slam_data_log {

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const GrayImage &image, const double time_stamp_s) {
    return RecordImage(package_id, 1, image.rows(), image.cols(), image.data(), time_stamp_s);
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const GrayImage &image) {
    return RecordImage(package_id, 1, image.rows(), image.cols(), image.data(), GetSystemTimestamp());
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const RgbImage &image, const double time_stamp_s) {
    return RecordImage(package_id, 3, image.rows(), image.cols(), image.data(), time_stamp_s);
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const RgbImage &image) {
    return RecordImage(package_id, 3, image.rows(), image.cols(), image.data(), GetSystemTimestamp());
}

bool BinaryDataLog::RecordImage(const uint16_t package_id, const int32_t channels, const int32_t image_rows, const int32_t image_cols, const uint8_t *data_ptr,
                                const double time_stamp_s) {
    RETURN_FALSE_IF(file_w_ptr_ == nullptr);
    RETURN_FALSE_IF(data_ptr == nullptr);

    const auto it = packages_id_with_objects_.find(package_id);
    if (it == packages_id_with_objects_.end()) {
        ReportError("[DataLog] Package id " << package_id << " is not registered.");
        return false;
    }

    // Check image size.
    const uint32_t pixel_value_size = channels * image_rows * image_cols;
    // pixel_value, channel, rows, cols.
    const uint32_t image_data_size = pixel_value_size + 1 + 2 + 2;

    // Write the offset to the next package data.
    // offset, package_id, timestamp, binary_data, check_byte.
    const uint32_t offset = 4 + 2 + 8 + image_data_size + 1;
    file_w_ptr_->write(reinterpret_cast<const char *>(&offset), 4);
    uint8_t sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&offset), 4, 0);
    // Write the package id.
    file_w_ptr_->write(reinterpret_cast<const char *>(&it->first), 2);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&it->first), 2, sum_check_byte);
    // Write the system timestamp.
    const double timestamp = time_stamp_s;
    file_w_ptr_->write(reinterpret_cast<const char *>(&timestamp), 8);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&timestamp), 8, sum_check_byte);

    // Write the binary data.
    // Write image channels.
    uint8_t temp_channels = static_cast<uint8_t>(channels);
    file_w_ptr_->write(reinterpret_cast<const char *>(&temp_channels), 1);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&temp_channels), 1, sum_check_byte);
    // Write image rows/height.
    uint16_t temp_rows = static_cast<uint16_t>(image_rows);
    file_w_ptr_->write(reinterpret_cast<const char *>(&temp_rows), 2);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&temp_rows), 2, sum_check_byte);
    // Write image cols/width.
    uint16_t temp_cols = static_cast<uint16_t>(image_cols);
    file_w_ptr_->write(reinterpret_cast<const char *>(&temp_cols), 2);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&temp_cols), 2, sum_check_byte);
    // Write image pixel value.
    file_w_ptr_->write(reinterpret_cast<const char *>(data_ptr), pixel_value_size);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(data_ptr), pixel_value_size, sum_check_byte);

    // Write the summary check byte.
    file_w_ptr_->write(reinterpret_cast<const char *>(&sum_check_byte), 1);
    return true;
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const Mat &matrix) { return RecordPackage(package_id, matrix, GetSystemTimestamp()); }

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const Mat &matrix, const double time_stamp_s) {
    RETURN_FALSE_IF(file_w_ptr_ == nullptr);
    RETURN_FALSE_IF(matrix.rows() < 1 || matrix.cols() < 1);

    const auto it = packages_id_with_objects_.find(package_id);
    if (it == packages_id_with_objects_.end()) {
        ReportError("[DataLog] Package id " << package_id << " is not registered.");
        return false;
    }

    // Check image size.
    const uint32_t element_num = matrix.rows() * matrix.cols() * sizeof(float);
    // Matrix elements, rows, cols.
    const uint32_t matrix_data_size = element_num + 2 + 2;

    // Write the offset to the next package data.
    // offset, package_id, timestamp, binary_data, check_byte.
    const uint32_t offset = 4 + 2 + 8 + matrix_data_size + 1;
    file_w_ptr_->write(reinterpret_cast<const char *>(&offset), 4);
    uint8_t sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&offset), 4, 0);
    // Write the package id.
    file_w_ptr_->write(reinterpret_cast<const char *>(&it->first), 2);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&it->first), 2, sum_check_byte);
    // Write the system timestamp.
    const double timestamp = time_stamp_s;
    file_w_ptr_->write(reinterpret_cast<const char *>(&timestamp), 8);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&timestamp), 8, sum_check_byte);

    // Write the binary data.
    // Write matrix rows/height.
    uint16_t temp_rows = static_cast<uint16_t>(matrix.rows());
    file_w_ptr_->write(reinterpret_cast<const char *>(&temp_rows), 2);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&temp_rows), 2, sum_check_byte);
    // Write matrix cols/width.
    uint16_t temp_cols = static_cast<uint16_t>(matrix.cols());
    file_w_ptr_->write(reinterpret_cast<const char *>(&temp_cols), 2);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&temp_cols), 2, sum_check_byte);
    // Write matrix element value.
    MatImgF row_major_matrix = matrix;
    file_w_ptr_->write(reinterpret_cast<const char *>(row_major_matrix.data()), element_num);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(row_major_matrix.data()), element_num, sum_check_byte);

    // Write the summary check byte.
    file_w_ptr_->write(reinterpret_cast<const char *>(&sum_check_byte), 1);
    return true;
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<uint8_t> &data_bytes, const ItemType type) {
    return RecordPackage(package_id, data_bytes, type, GetSystemTimestamp());
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<uint8_t> &data_bytes, const ItemType type, const double time_stamp_s) {
    RETURN_FALSE_IF(data_bytes.empty());

    const auto it = packages_id_with_objects_.find(package_id);
    if (it == packages_id_with_objects_.end()) {
        ReportError("[DataLog] Package id " << package_id << " is not registered.");
        return false;
    }

    // TODO: Now only support ItemType::kPngImage.
    RETURN_FALSE_IF(type != ItemType::kPngImage);

    // Check png image size.
    const uint32_t num_of_bytes = static_cast<uint32_t>(data_bytes.size());
    const uint32_t png_image_data_size = 4 + num_of_bytes;

    // Write the offset to the next package data.
    // offset, package_id, timestamp, binary_data, check_byte.
    const uint32_t offset = 4 + 2 + 8 + png_image_data_size + 1;
    file_w_ptr_->write(reinterpret_cast<const char *>(&offset), 4);
    uint8_t sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&offset), 4, 0);
    // Write the package id.
    file_w_ptr_->write(reinterpret_cast<const char *>(&it->first), 2);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&it->first), 2, sum_check_byte);
    // Write the system timestamp.
    const double timestamp = time_stamp_s;
    file_w_ptr_->write(reinterpret_cast<const char *>(&timestamp), 8);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&timestamp), 8, sum_check_byte);

    // Write the binary data.
    // Write the number of date bytes.
    file_w_ptr_->write(reinterpret_cast<const char *>(&num_of_bytes), 4);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&num_of_bytes), 4, sum_check_byte);
    // Directly write all data bytes.
    file_w_ptr_->write(reinterpret_cast<const char *>(data_bytes.data()), num_of_bytes);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(data_bytes.data()), num_of_bytes, sum_check_byte);

    // Write the summary check byte.
    file_w_ptr_->write(reinterpret_cast<const char *>(&sum_check_byte), 1);
    return true;
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<Vec3> &points_cloud) { return RecordPackage(package_id, points_cloud, 1); }

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<Vec3> &points_cloud, const double time_stamp_s) {
    return RecordPackage(package_id, points_cloud, 1, time_stamp_s);
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<Vec3> &points_cloud, const int32_t step) {
    return RecordPackage(package_id, points_cloud, GetSystemTimestamp(), step);
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<Vec3> &points_cloud, const int32_t step, const double time_stamp_s) {
    RETURN_FALSE_IF(points_cloud.empty() || step < 1);

    const auto it = packages_id_with_objects_.find(package_id);
    if (it == packages_id_with_objects_.end()) {
        ReportError("[DataLog] Package id " << package_id << " is not registered.");
        return false;
    }

    // Check png image size.
    const uint32_t num_of_points = static_cast<uint32_t>(points_cloud.size()) / step;
    const uint32_t point_cloud_data_size = 4 + num_of_points * 3 * sizeof(float);

    // Write the offset to the next package data.
    // offset, package_id, timestamp, binary_data, check_byte.
    const uint32_t offset = 4 + 2 + 8 + point_cloud_data_size + 1;
    file_w_ptr_->write(reinterpret_cast<const char *>(&offset), 4);
    uint8_t sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&offset), 4, 0);
    // Write the package id.
    file_w_ptr_->write(reinterpret_cast<const char *>(&it->first), 2);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&it->first), 2, sum_check_byte);
    // Write the system timestamp.
    const double timestamp = time_stamp_s;
    file_w_ptr_->write(reinterpret_cast<const char *>(&timestamp), 8);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&timestamp), 8, sum_check_byte);

    // Write the binary data.
    // Write the number of date bytes.
    file_w_ptr_->write(reinterpret_cast<const char *>(&num_of_points), 4);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&num_of_points), 4, sum_check_byte);
    // Iterate points cloud, directly write all data bytes.
    uint32_t cnt = 0;
    for (uint32_t id = 0; id < points_cloud.size(); id += step) {
        const auto &point = points_cloud[id];
        for (uint32_t i = 0; i < 3; ++i) {
            file_w_ptr_->write(reinterpret_cast<const char *>(&point[i]), 4);
            sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&point[i]), 4, sum_check_byte);
        }
        ++cnt;
        BREAK_IF(cnt >= num_of_points);
    }

    // Write the summary check byte.
    file_w_ptr_->write(reinterpret_cast<const char *>(&sum_check_byte), 1);
    return true;
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<Vec3> &points_cloud, const std::vector<RgbPixel> &point_colors) {
    return RecordPackage(package_id, points_cloud, point_colors, 1);
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<Vec3> &points_cloud, const std::vector<RgbPixel> &point_colors,
                                  const double time_stamp_s) {
    return RecordPackage(package_id, points_cloud, point_colors, 1, time_stamp_s);
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<Vec3> &points_cloud, const std::vector<RgbPixel> &point_colors,
                                  const int32_t step) {
    return RecordPackage(package_id, points_cloud, point_colors, step, GetSystemTimestamp());
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<Vec3> &points_cloud, const std::vector<RgbPixel> &point_colors,
                                  const int32_t step, const double time_stamp_s) {
    RETURN_FALSE_IF(file_w_ptr_ == nullptr || points_cloud.empty() || points_cloud.size() != point_colors.size() || step < 1);

    const auto it = packages_id_with_objects_.find(package_id);
    if (it == packages_id_with_objects_.end()) {
        ReportError("[DataLog] Package id " << package_id << " is not registered.");
        return false;
    }

    RETURN_FALSE_IF(it->second->items.size() != 1 || it->second->items.front().type != ItemType::kRgbPointCloud);
    RETURN_FALSE_IF(points_cloud.size() / step > (UINT32_MAX - 19u) / (3 * sizeof(float) + 3 * sizeof(uint8_t)));

    // Compute the packed point cloud size.
    const uint32_t num_of_points = static_cast<uint32_t>(points_cloud.size() / step);
    const uint32_t point_cloud_data_size = 4 + num_of_points * (3 * sizeof(float) + 3 * sizeof(uint8_t));

    // Write the offset to the next package data.
    // offset, package_id, timestamp, binary_data, check_byte.
    const uint32_t offset = 4 + 2 + 8 + point_cloud_data_size + 1;
    file_w_ptr_->write(reinterpret_cast<const char *>(&offset), 4);
    uint8_t sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&offset), 4, 0);
    // Write the package id.
    file_w_ptr_->write(reinterpret_cast<const char *>(&it->first), 2);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&it->first), 2, sum_check_byte);
    // Write the system timestamp.
    const double timestamp = time_stamp_s;
    file_w_ptr_->write(reinterpret_cast<const char *>(&timestamp), 8);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&timestamp), 8, sum_check_byte);

    // Write the binary data.
    // Write the number of points.
    file_w_ptr_->write(reinterpret_cast<const char *>(&num_of_points), 4);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&num_of_points), 4, sum_check_byte);
    // Iterate points cloud, directly write all data bytes.
    for (uint32_t i = 0; i < num_of_points; ++i) {
        const size_t index = static_cast<size_t>(i) * step;
        const auto &point = points_cloud[index];
        for (uint32_t axis = 0; axis < 3; ++axis) {
            file_w_ptr_->write(reinterpret_cast<const char *>(&point[axis]), sizeof(float));
            sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&point[axis]), sizeof(float), sum_check_byte);
        }
        const auto &color = point_colors[index];
        const std::array<uint8_t, 3> rgb {color.r, color.g, color.b};
        file_w_ptr_->write(reinterpret_cast<const char *>(rgb.data()), rgb.size() * sizeof(uint8_t));
        sum_check_byte = SummaryBytes(rgb.data(), rgb.size() * sizeof(uint8_t), sum_check_byte);
    }

    // Write the summary check byte.
    file_w_ptr_->write(reinterpret_cast<const char *>(&sum_check_byte), 1);
    return true;
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<std::pair<Vec3, Vec3>> &line_cloud) {
    return RecordPackage(package_id, line_cloud, GetSystemTimestamp());
}

bool BinaryDataLog::RecordPackage(const uint16_t package_id, const std::vector<std::pair<Vec3, Vec3>> &line_cloud, const double time_stamp_s) {
    RETURN_FALSE_IF(line_cloud.empty());

    const auto it = packages_id_with_objects_.find(package_id);
    if (it == packages_id_with_objects_.end()) {
        ReportError("[DataLog] Package id " << package_id << " is not registered.");
        return false;
    }

    // Check point cloud size.
    const uint32_t num_of_lines = static_cast<uint32_t>(line_cloud.size());
    const uint32_t line_cloud_data_size = 4 + num_of_lines * 2 * 3 * sizeof(float);

    // Write the offset to the next package data.
    const uint32_t offset = 4 + 2 + 8 + line_cloud_data_size + 1;
    file_w_ptr_->write(reinterpret_cast<const char *>(&offset), 4);
    uint8_t sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&offset), 4, 0);
    // Write the package id.
    file_w_ptr_->write(reinterpret_cast<const char *>(&it->first), 2);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&it->first), 2, sum_check_byte);
    // Write the system timestamp.
    const double timestamp = time_stamp_s;
    file_w_ptr_->write(reinterpret_cast<const char *>(&timestamp), 8);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&timestamp), 8, sum_check_byte);

    // Write the binary data.
    // Write the number of lines.
    file_w_ptr_->write(reinterpret_cast<const char *>(&num_of_lines), 4);
    sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&num_of_lines), 4, sum_check_byte);
    // Iterate lines cloud, directly write all data bytes.
    for (const auto &line: line_cloud) {
        // Point 1
        for (uint32_t i = 0; i < 3; ++i) {
            file_w_ptr_->write(reinterpret_cast<const char *>(&line.first[i]), 4);
            sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&line.first[i]), 4, sum_check_byte);
        }
        // Point 2
        for (uint32_t i = 0; i < 3; ++i) {
            file_w_ptr_->write(reinterpret_cast<const char *>(&line.second[i]), 4);
            sum_check_byte = SummaryBytes(reinterpret_cast<const uint8_t *>(&line.second[i]), 4, sum_check_byte);
        }
    }

    // Write the summary check byte.
    file_w_ptr_->write(reinterpret_cast<const char *>(&sum_check_byte), 1);
    return true;
}

}  // namespace slam_data_log
