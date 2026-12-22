#ifndef COORDINATES_PROCESSOR_H
#define COORDINATES_PROCESSOR_H

#include "rclcpp/rclcpp.hpp"

#include "visualization_msgs/msg/marker.hpp"
#include "geometry_msgs/msg/point.hpp"

#include <memory>
#include <unordered_set>

/**
 * @brief Stores the 3D coordinates of a hint.
 */
struct Coordinates
{
    double x{0.0};
    double y{0.0};
    double z{0.0};

    /**
     * @brief Compares two coordinate sets for equality.
     * @param other Coordinates to compare against
     * @return True if all coordinate components are equal, false otherwise
     */
    bool operator==(const Coordinates& other) const
    {
        return x == other.x &&
               y == other.y &&
               z == other.z;
    }
};

/**
 * @brief Provides a hash function for storing coordinates in an unordered set.
 */
struct CoordinatesHash
{
    /**
     * @brief Computes a combined hash of the coordinate components.
     * @param c Coordinates to hash
     * @return Hash value representing the coordinates
     */
    std::size_t operator()(const Coordinates& c) const
    {
        std::size_t h1 = std::hash<double>{}(c.x);
        std::size_t h2 = std::hash<double>{}(c.y);
        std::size_t h3 = std::hash<double>{}(c.z);

        return h1 ^ (h2 << 1) ^ (h3 << 2);
    }
};

/**
 * @brief Processes hint coordinates and publishes visualization markers at those locations.
 */
class CoordinatesProcessor: public rclcpp::Node
{
public:

    /**
     * @brief Constructs the coordinates processor and initializes ROS interfaces.
     * @param options Configuration options for Node initialization
     */
    explicit CoordinatesProcessor(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    Coordinates current_hint_coordinates_;
    std::unordered_set<Coordinates, CoordinatesHash> found_hints_{};

    rclcpp::Subscription < geometry_msgs::msg::Point > ::SharedPtr hint_coordinates_subscription_;
    rclcpp::Publisher < visualization_msgs::msg::Marker > ::SharedPtr visualization_marker_publisher_;

    /**
     * @brief Processes received hint coordinates.
     * @param msg Message containing the next hint's coordinates
     */
    void hintCoordinatesTopicCallback(geometry_msgs::msg::Point::UniquePtr msg);

    /**
     * @brief Publishes a circular visualization marker at the new hint coordinates.
     */
    void publishVisualizationMarker();

    /**
     * @brief Normalizes an angle to the range [-pi, pi].
     * @param angle Angle to normalize in radians
     * @return Normalized angle in radians
     */
    double normalizeAngle(double angle) const;
};

#endif