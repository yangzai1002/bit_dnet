/**
 * @file
 * @brief  Read configure parameters from XML file.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef READ_CONFIG_H
#define READ_CONFIG_H

#include <libxml/parser.h>
#include <iostream>
#include <stdio.h>
#include "globalvariables.h"

int ReadParameter(const char *szDocName)
{
	xmlDocPtr doc; //define parsed doc pointer

	xmlNodePtr curNode; //define node pointer

	xmlChar *sectval; //temple string variable

	//char *szDocName = "system_configure.xml";

	doc = xmlReadFile(szDocName, "utf-8", XML_PARSE_RECOVER); //parse doc

	if (NULL == doc)

	{
		fprintf(stderr, "Document not parsed successfully.\n");
		return -1;
	}

	curNode = xmlDocGetRootElement(doc); //get doc root element

	if (NULL == curNode)

	{

		fprintf(stderr, "Empty configure document.\n");

		xmlFreeDoc(doc);

		return -1;
	}

	/*"atalog" is the root type in this example*/

	if (xmlStrcmp(curNode->name, BAD_CAST "parameters"))

	{

		fprintf(stderr, "Document of the wrong type, root node is not 'parameters'.\n");

		xmlFreeDoc(doc);

		return -1;
	}
	//printf("Read configure parameters...\n");
	curNode = curNode->xmlChildrenNode;

	while (curNode != NULL)
	{
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_SINGLE_LINE_LIDAR_MAX_DETECT_DISTANCE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_SINGLE_LINE_LIDAR_MAX_DETECT_DISTANCE = atof((char *)sectval);

			xmlFree(sectval);
		}

		//curNode = curNode->next;

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_TRAJ_LENGTH_THRESHOLD")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_TRAJ_LENGTH_THRESHOLD = atof((char *)sectval);

			//printf("p_traj_length = %f\n", p_traj_length);

			xmlFree(sectval);
		}
		//curNode = curNode->next;

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CURVATURE_THRESHOLD")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CURVATURE_THRESHOLD = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_LONG_PREVIEW_DISTANCE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_LONG_PREVIEW_DISTANCE = atof((char *)sectval);

			xmlFree(sectval);
		}
		//curNode = curNode->next;

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_SHORT_PREVIEW_DISTANCE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_SHORT_PREVIEW_DISTANCE = atof((char *)sectval);

			xmlFree(sectval);
		}
		//curNode = curNode->next;

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CURVATURE_GAIN")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CURVATURE_GAIN = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_YAW_RATE_GAIN")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_YAW_RATE_GAIN = atof((char *)sectval);

			xmlFree(sectval);
		}

		// if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_YAW_RATE_GAIN_1")))
		// {
		// 	sectval = xmlNodeGetContent(curNode);

		// 	CONF_YAW_RATE_GAIN_1 = atof((char *)sectval);

		// 	xmlFree(sectval);
		// }

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MAX_VELOCITY")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MAX_VELOCITY = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MAX_YAW_RATE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MAX_YAW_RATE = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_SINGLELINE_LIDAR_RTS_X")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_SINGLELINE_LIDAR_RTS_X = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_SINGLELINE_LIDAR_RTS_Y")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_SINGLELINE_LIDAR_RTS_Y = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_SINGLELINE_LIDAR_RTS_Z")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_SINGLELINE_LIDAR_RTS_Z = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_SINGLELINE_LIDAR_RTS_ROLL")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_SINGLELINE_LIDAR_RTS_ROLL = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_SINGLELINE_LIDAR_RTS_PITCH")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_SINGLELINE_LIDAR_RTS_PITCH = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_SINGLELINE_LIDAR_RTS_YAW")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_SINGLELINE_LIDAR_RTS_YAW = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MULTILINE_LIDAR_RTS_X")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MULTILINE_LIDAR_RTS_X = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MULTILINE_LIDAR_RTS_Y")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MULTILINE_LIDAR_RTS_Y = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MULTILINE_LIDAR_RTS_Z")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MULTILINE_LIDAR_RTS_Z = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MULTILINE_LIDAR_RTS_ROLL")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MULTILINE_LIDAR_RTS_ROLL = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MULTILINE_LIDAR_RTS_PITCH")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MULTILINE_LIDAR_RTS_PITCH = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MULTILINE_LIDAR_RTS_YAW")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MULTILINE_LIDAR_RTS_YAW = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CAMERA_RTS_X")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CAMERA_RTS_X = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CAMERA_RTS_Y")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CAMERA_RTS_Y = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CAMERA_RTS_Z")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CAMERA_RTS_Z = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CAMERA_RTS_ROLL")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CAMERA_RTS_ROLL = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CAMERA_RTS_PITCH")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CAMERA_RTS_PITCH = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CAMERA_RTS_YAW")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CAMERA_RTS_YAW = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_HORIZONTAL_DETECT_OBSTACLE_HEIGHT")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_HORIZONTAL_DETECT_OBSTACLE_HEIGHT = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_UXM30LXEW_SCAN_ANGLE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_UXM30LXEW_SCAN_ANGLE = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MAX_TRAVERSE_HEIGHT")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MAX_TRAVERSE_HEIGHT = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MAX_TRAVERSE_DEPTH")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MAX_TRAVERSE_DEPTH = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_OCCUPANCY_THRESHOLD")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_OCCUPANCY_THRESHOLD = atof((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_FUSED_POINTCLOUD_FRAME_NUMBER")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_FUSED_POINTCLOUD_FRAME_NUMBER = atoi((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_NDT_CELL_SIZE_GAIN")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_NDT_CELL_SIZE_GAIN = atof((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_HAS_SINGLELINELIDAR_SENSE_MODULE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_HAS_SINGLELINELIDAR_SENSE_MODULE = atoi((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_HAS_MULTIPLELINELIDAR_SENSE_MODULE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_HAS_MULTIPLELINELIDAR_SENSE_MODULE = atoi((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_HAS_CAMERA_SENSE_MODULE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_HAS_CAMERA_SENSE_MODULE = atoi((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_LMS151_IP_ADDRESS")))
		{
			sectval = xmlNodeGetContent(curNode);
			std::string s = (char *)sectval;
			CONF_LMS151_IP_ADDRESS = s.c_str();
			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_LMS151_PORT_NUMBER")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_LMS151_PORT_NUMBER = atoi((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_XWGI_COM_NUMBER")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_XWGI_COM_NUMBER = atoi((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_XWGI_COM_BAUT")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_XWGI_COM_BAUT = atoi((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_VEHICLE_IP_ADDRESS")))
		{
			sectval = xmlNodeGetContent(curNode);
			std::string s = (char *)sectval;
			CONF_VEHICLE_IP_ADDRESS = s.c_str();
			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_VEHICLE_COM_PORT_NUMBER")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_VEHICLE_COM_PORT_NUMBER = atoi((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MAX_REMOTE_CONTROL_LINE_RATE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MAX_REMOTE_CONTROL_LINE_RATE = atof((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MAX_REMOTE_CONTROL_ROT_RATE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MAX_REMOTE_CONTROL_ROT_RATE = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_IF_SHOW_LOCALMAP")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_IF_SHOW_LOCALMAP = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_LOCALMAP_SHOW_WIDTH")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_LOCALMAP_SHOW_WIDTH = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_LOCALMAP_SHOW_LENGTH")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_LOCALMAP_SHOW_LENGTH = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_LOCALMAP_ROBOT_WIDTH")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_LOCALMAP_ROBOT_WIDTH = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_LOCALMAP_ROBOT_LENGTH")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_LOCALMAP_ROBOT_LENGTH = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_GRID_MAP_SIZEX")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_GRID_MAP_SIZEX = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_GRID_MAP_SIZEY")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_GRID_MAP_SIZEY = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_GRID_MAP_SIZEZ")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_GRID_MAP_SIZEZ = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CELL_SIZEX")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CELL_SIZEX = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CELL_SIZEY")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CELL_SIZEY = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CELL_SIZEZ")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CELL_SIZEZ = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_NAVIGATION_LASER_ANGLE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_NAVIGATION_LASER_ANGLE = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CSPACE_OBSTACLE_RADIUS")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CSPACE_OBSTACLE_RADIUS = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CSPACE_AVOIDANCE_RADIUS")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CSPACE_AVOIDANCE_RADIUS = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MAPNAV_SLEEP_TIME")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MAPNAV_SLEEP_TIME = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_PATH_PLANNING_SLEEP_TIME")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_PATH_PLANNING_SLEEP_TIME = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_LASER_TIMEOUT")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_LASER_TIMEOUT = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_PERFORM_ENVIRONMENT_SCAN")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_PERFORM_ENVIRONMENT_SCAN = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_HIGH_CURVATURE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_HIGH_CURVATURE = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_IMPASSIBLE_CURVATURE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_IMPASSIBLE_CURVATURE = atof((char *)sectval);

			xmlFree(sectval);
		}

		//axy

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CANNET_PORT_NUMBER")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_CANNET_PORT_NUMBER = atoi((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_CANNET_IP_ADDRESS")))
		{
			sectval = xmlNodeGetContent(curNode);
			std::string s = (char *)sectval;
			CONF_CANNET_IP_ADDRESS = s.c_str();
			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_PLATFORM_DEBUG_MODE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_PLATFORM_DEBUG_MODE = atoi((char *)sectval);

			xmlFree(sectval);
		}
		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_VEHICLE2_COM_PORT_NUMBER")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_VEHICLE2_COM_PORT_NUMBER = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_VEHICLE2_IP_ADDRESS")))
		{
			sectval = xmlNodeGetContent(curNode);
			std::string s = (char *)sectval;
			CONF_VEHICLE2_IP_ADDRESS = s.c_str();
			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_OCU1_PORT_NUMBER")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_OCU1_PORT_NUMBER = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_OCU1_IP_ADDRESS")))
		{
			sectval = xmlNodeGetContent(curNode);
			std::string s = (char *)sectval;
			CONF_OCU1_IP_ADDRESS = s.c_str();
			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_DATALOGGER_PORT_NUMBER")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_DATALOGGER_PORT_NUMBER = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_DATALOGGER_IP_ADDRESS")))
		{
			sectval = xmlNodeGetContent(curNode);
			std::string s = (char *)sectval;
			CONF_DATALOGGER_IP_ADDRESS = s.c_str();
			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_OCU2_PORT_NUMBER")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_OCU2_PORT_NUMBER = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_OCU2_IP_ADDRESS")))
		{
			sectval = xmlNodeGetContent(curNode);
			std::string s = (char *)sectval;
			CONF_OCU2_IP_ADDRESS = s.c_str();
			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_OCU3_PORT_NUMBER")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_OCU3_PORT_NUMBER = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_OCU3_IP_ADDRESS")))
		{
			sectval = xmlNodeGetContent(curNode);
			std::string s = (char *)sectval;
			CONF_OCU3_IP_ADDRESS = s.c_str();
			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MAX_LANE_LENGTH")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MAX_LANE_LENGTH = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_MIN_DRIVABLE_DISTANCE_TOWARDS_COLLISION")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_MIN_DRIVABLE_DISTANCE_TOWARDS_COLLISION = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_NUM_OFFSETS")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_NUM_OFFSETS = atoi((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_OFFSET_WIDTH")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_OFFSET_WIDTH = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_PARALLELISM_START_DISTANCE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_PARALLELISM_START_DISTANCE = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_GP_ACCELERATION")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_GP_ACCELERATION = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_GP_DECELERATION")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_GP_DECELERATION = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_GP_EMERGENCY_DECELERATION")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_GP_EMERGENCY_DECELERATION = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_GP_MAX_VELOCITY")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_GP_MAX_VELOCITY = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_ORIGIN_LATITUDE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_ORIGIN_LATITUDE = atof((char *)sectval);

			xmlFree(sectval);
		}

		if ((!xmlStrcmp(curNode->name, (const xmlChar *)"CONF_ORIGIN_LONGITUDE")))
		{
			sectval = xmlNodeGetContent(curNode);

			CONF_ORIGIN_LONGITUDE = atof((char *)sectval);

			xmlFree(sectval);
		}

		curNode = curNode->next;
	}

	xmlFreeDoc(doc);

	return 0;
};
#endif // READ_CONFIG_H
