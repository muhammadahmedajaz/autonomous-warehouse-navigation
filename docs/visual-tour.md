# Visual walkthrough

[← Project overview](../README.md) · [Watch the full walkthrough at 10×](media/warehouse-navigation-demo.mp4) · [Mission controller](../warehouse_sim/scripts/mission_controller.py) · [Trial data](../warehouse_sim/results/10_validation/validation_summary.csv)

These are original captures from the archived Gazebo and RViz simulation. Click any image to open its file. The screenshots show the environment and navigation tools; the five mission outcomes are documented separately in the trial logs.

## Warehouse world

[![Warehouse world](media/01-warehouse-overview.jpg)](media/01-warehouse-overview.jpg)

A wide Gazebo view of the aisles, racks, and loading station.

## Loading station

[![Loading station](media/02-loading-station.jpg)](media/02-loading-station.jpg)

The differential-drive robot at its simulated home and cargo station.

## SLAM in progress

[![SLAM in progress](media/03-slam-in-progress.jpg)](media/03-slam-in-progress.jpg)

The occupancy map being built as the simulated robot moves through the warehouse.

## Saved map

[![Saved map](media/04-saved-warehouse-map.jpg)](media/04-saved-warehouse-map.jpg)

An RViz view of free space and occupied regions in the completed map.

## Nav2 costmap

[![Nav2 costmap](media/05-nav2-costmap.jpg)](media/05-nav2-costmap.jpg)

Inflated obstacle regions around the warehouse racks and boxes.

## LiDAR and navigation

[![LiDAR and navigation](media/06-lidar-and-navigation.jpg)](media/06-lidar-and-navigation.jpg)

Live simulated LiDAR returns overlaid on the navigation view in RViz.

## Robot at floor level

[![Robot at floor level](media/07-robot-in-aisle.jpg)](media/07-robot-in-aisle.jpg)

A closer Gazebo view of the robot platform beside the warehouse racks.

## Warehouse layout

[![Overhead warehouse layout](media/08-warehouse-layout.jpg)](media/08-warehouse-layout.jpg)

An overhead Gazebo view shows the aisles, storage racks, and designated floor areas.
