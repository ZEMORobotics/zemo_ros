#ifndef ZEMO_BEHAVIOR_TREE__POSE_2D_HPP_
#define ZEMO_BEHAVIOR_TREE__POSE_2D_HPP_

#include <string>
#include <vector>

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/point.hpp"

namespace BT
{
    struct Pose2D
    {
        double x{0.0};
        double y{0.0};
        double theta{0.0};
    };

    inline Pose2D mirrorPose(const Pose2D& pose)
    {
        Pose2D p = pose;
        p.y *= -1.0;
        return p;
    }

    template<>
    inline Pose2D convertFromString(StringView str)
    {
        auto parts = splitString(str, ';');
        if (parts.size() != 3U)
            throw RuntimeError("invalid input)");
        else
        {
            Pose2D output;
            output.x = convertFromString<double>(parts[0]);
            output.y = convertFromString<double>(parts[1]);
            output.theta = convertFromString<double>(parts[2]);
            return output;
        }
    }
    

    template<>
    inline std::vector<Pose2D> convertFromString(StringView str)
    {
        std::vector<Pose2D> output;

        auto posesParts = splitString(str, '|');
        for (auto &posePart : posesParts) 
        {
            auto parts = splitString(posePart, ';');
            if (parts.size() != 3)
                throw RuntimeError("invalid input)");
            else 
            {
                Pose2D pose;
                pose.x = convertFromString<double>(parts[0]);
                pose.y = convertFromString<double>(parts[1]);
                pose.theta = convertFromString<double>(parts[2]);
                output.push_back(pose);
            }
        }

        return output;
    }

    template<>
    inline std::vector<geometry_msgs::msg::Point> convertFromString(StringView str)
    {
        std::vector<geometry_msgs::msg::Point> output;
        auto pointsParts = splitString(str, '|');
        for (auto &pointPart : pointsParts) 
        {
            auto parts = splitString(pointPart, ';');
            if (parts.size() != 2 && parts.size() != 3U)
                throw RuntimeError("invalid input)");
            else 
            {
                geometry_msgs::msg::Point point;
                point.x = convertFromString<double>(parts[0]);
                point.y = convertFromString<double>(parts[1]);
                if (parts.size() == 3U)
                    point.z = convertFromString<double>(parts[2]);
                output.push_back(point);
            }
        }

        return output;
    }

    inline Pose2D& operator+=(Pose2D& lhs, const Pose2D& rhs)
    {
        lhs.x += rhs.x;
        lhs.y += rhs.y;
        lhs.theta += rhs.theta;
        return lhs;
    }

    inline std::vector<Pose2D>& operator+=(std::vector<Pose2D>& lhs, const std::vector<Pose2D>& rhs)
    {
        assert(lhs.size() == rhs.size());
        for (std::size_t i = 0U; i < lhs.size(); ++i)
            lhs[i] += rhs[i];
        
        return lhs;
    }
}

#endif