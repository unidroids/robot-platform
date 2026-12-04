package com.robotour.oowclient.model

import org.json.JSONObject

data class TelemetryData(
    val rawJson: String,
    val loggerOn: Boolean? = null,
    val cameraOn: Boolean? = null,
    val lidarOn: Boolean? = null,
    val gamepadOn: Boolean? = null,
    val rtkOn: Boolean? = null,
    val driveOn: Boolean? = null,
    val fusionOn: Boolean? = null,
    val pilotManualOn: Boolean? = null,
    val missionRobotourOn: Boolean? = null,
    val missionMaratonOn: Boolean? = null,
    val missionExploreOn: Boolean? = null
) {
    companion object {
        fun fromJson(raw: String): TelemetryData {
            var logger: Boolean? = null
            var camera: Boolean? = null
            var lidar: Boolean? = null
            var gamepad: Boolean? = null
            var rtk: Boolean? = null
            var drive: Boolean? = null
            var fusion: Boolean? = null
            var pilotManual: Boolean? = null
            var missionRobotour: Boolean? = null
            var missionMaraton: Boolean? = null
            var missionExplore: Boolean? = null

            try {
                val json = JSONObject(raw)
                if (json.has("logger_status")) {
                    logger = json.optString("logger_status").equals("ON", ignoreCase = true)
                }
                if (json.has("camera_status")) {
                    camera = json.optString("camera_status").equals("ON", ignoreCase = true)
                }
                if (json.has("lidar_status")) {
                    lidar = json.optString("lidar_status").equals("ON", ignoreCase = true)
                } else if (json.has("LIDAR")) {
                    val lidarVal = json.optString("LIDAR")
                    lidar = lidarVal.startsWith("OK", ignoreCase = true) || lidarVal.startsWith("RUNNING", ignoreCase = true)
                }
                if (json.has("gamepad_status")) {
                    gamepad = json.optString("gamepad_status").equals("ON", ignoreCase = true)
                }
                if (json.has("rtk_status")) {
                    rtk = json.optString("rtk_status").equals("ON", ignoreCase = true)
                }
                if (json.has("drive_status")) {
                    drive = json.optString("drive_status").equals("ON", ignoreCase = true)
                }
                if (json.has("fusion_status")) {
                    fusion = json.optString("fusion_status").equals("ON", ignoreCase = true)
                }
                if (json.has("pilot_manual_status")) {
                    pilotManual = json.optString("pilot_manual_status").equals("ON", ignoreCase = true)
                }
                if (json.has("mission_robotour_status")) {
                    missionRobotour = json.optString("mission_robotour_status").equals("ON", ignoreCase = true) || json.optString("mission_robotour_status").equals("RUNNING", ignoreCase = true)
                } else if (json.optString("service").equals("MISSION-ROBOTOUR", ignoreCase = true) && json.has("running")) {
                    missionRobotour = json.optBoolean("running")
                }
                if (json.has("mission_maraton_status")) {
                    missionMaraton = json.optString("mission_maraton_status").equals("ON", ignoreCase = true) || json.optString("mission_maraton_status").equals("RUNNING", ignoreCase = true)
                } else if (json.optString("service").equals("MISSION-MARATON", ignoreCase = true) && json.has("running")) {
                    missionMaraton = json.optBoolean("running")
                }
                if (json.has("mission_explore_status")) {
                    missionExplore = json.optString("mission_explore_status").equals("ON", ignoreCase = true) || json.optString("mission_explore_status").equals("RUNNING", ignoreCase = true)
                } else if (json.optString("service").equals("MISSION-EXPLORE", ignoreCase = true) && json.has("running")) {
                    missionExplore = json.optBoolean("running")
                }
            } catch (_: Exception) {
                // Return data with raw string if parsing fails
            }

            return TelemetryData(
                rawJson = raw,
                loggerOn = logger,
                cameraOn = camera,
                lidarOn = lidar,
                gamepadOn = gamepad,
                rtkOn = rtk,
                driveOn = drive,
                fusionOn = fusion,
                pilotManualOn = pilotManual,
                missionRobotourOn = missionRobotour,
                missionMaratonOn = missionMaraton,
                missionExploreOn = missionExplore
            )
        }
    }
}
