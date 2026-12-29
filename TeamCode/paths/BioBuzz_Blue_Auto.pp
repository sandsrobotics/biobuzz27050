{
  "version": "1.5.0",
  "startPoint": {
    "x": 88.5,
    "y": 132.5,
    "headingDeg": 270,
    "name": "BLUE auto start (88.5,132.5,270): shoot preload, drive straight out from wall, turn toward garden.",
    "locked": true
  },
  "lines": [
    {
      "id": "blue-preload-shot",
      "kind": "atomic",
      "name": "SHOOT 4 PRELOADS into near HIVE at 1675 RPM (stationary)",
      "endPoint": {
        "x": 88.5,
        "y": 132.5,
        "name": "Preload shot at start"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 270
      },
      "color": "#eab308",
      "locked": false,
      "waitAfterMs": 2000,
      "waitAfterName": "Feed preload for 2.0 s after flywheel is ready"
    },
    {
      "id": "blue-clear-wall",
      "kind": "atomic",
      "name": "Drive straight forward clear of wall (heading 90)",
      "endPoint": {
        "x": 88.5,
        "y": 127.5,
        "name": "Wall-clear point"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 270
      },
      "color": "#eab308",
      "locked": false
    },
    {
      "id": "blue-to-garden",
      "kind": "atomic",
      "name": "To garden (turns while it curves)",
      "endPoint": {
        "x": 114.5,
        "y": 131.7875,
        "name": "Garden lineup"
      },
      "controlPoints": [
        {
          "x": 90.5,
          "y": 115.5
        },
        {
          "x": 101.5,
          "y": 131.5
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 0
      },
      "color": "#3b82f6",
      "locked": false
    },
    {
      "id": "blue-into-garden",
      "kind": "atomic",
      "name": "Into garden (intake ON)",
      "endPoint": {
        "x": 131.3,
        "y": 131.7875,
        "name": "Garden pickup, sweeping along the audience wall"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 0,
        "endDeg": 0
      },
      "color": "#f97316",
      "locked": false,
      "waitAfterMs": 1000,
      "waitAfterName": "Garden dwell, intake ON (1 s)"
    },
    {
      "id": "blue-garden-to-far",
      "kind": "atomic",
      "name": "Garden to far spot (curve)",
      "endPoint": {
        "x": 89.5,
        "y": 25.5,
        "name": "Far HIVE shot spot (turret aims 47 deg left)"
      },
      "controlPoints": [
        {
          "x": 101.8,
          "y": 67.9
        },
        {
          "x": 127.1,
          "y": 38.8
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 0,
        "endDeg": 55
      },
      "color": "#f97316",
      "locked": false,
      "waitAfterMs": 2000,
      "waitAfterName": "SHOOT garden load at 1675 RPM (2.0 s feed)"
    },
    {
      "id": "blue-turn-to-flower",
      "kind": "atomic",
      "name": "Curve round to face rear flower, then lower the arm",
      "endPoint": {
        "x": 94.2,
        "y": 28.5,
        "name": "Flower lineup"
      },
      "controlPoints": [
        {
          "x": 105.5,
          "y": 21.5
        },
        {
          "x": 103.5,
          "y": 31.5
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 55,
        "endDeg": 270
      },
      "color": "#eab308",
      "locked": false,
      "waitAfterMs": 500,
      "waitAfterName": "Lower flower arm (0.5 s)"
    },
    {
      "id": "blue-into-flower",
      "kind": "atomic",
      "name": "Into rear flower (intake ON; arm down)",
      "endPoint": {
        "x": 94.2,
        "y": 18.0625,
        "name": "Rear flower pickup"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 270
      },
      "color": "#a855f7",
      "locked": false,
      "waitAfterMs": 4000,
      "waitAfterName": "Flower: sit still, intake ON (4 s)"
    },
    {
      "id": "blue-raise-flower-arm",
      "kind": "atomic",
      "name": "Raise rear flower arm in place",
      "endPoint": {
        "x": 94.2,
        "y": 18.0625,
        "name": "Raise flower arm"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 270
      },
      "color": "#eab308",
      "locked": false,
      "waitAfterMs": 500,
      "waitAfterName": "Raise flower arm for 0.5 s"
    },
    {
      "id": "blue-flower-to-far",
      "kind": "atomic",
      "name": "Back to far spot",
      "endPoint": {
        "x": 89.5,
        "y": 25.5,
        "name": "Second far shot (turret aims 83 deg right)"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 185
      },
      "color": "#a855f7",
      "locked": false,
      "waitAfterMs": 2000,
      "waitAfterName": "SHOOT flower load at 1675 RPM (2.0 s feed)"
    },
    {
      "id": "blue-hive-watch",
      "kind": "atomic",
      "name": "HIVE settle before park (camera present only)",
      "endPoint": {
        "x": 89.5,
        "y": 25.5,
        "name": "Far spot; HIVE watch"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 185,
        "endDeg": 185
      },
      "color": "#eab308",
      "locked": false,
      "waitAfterMs": 500,
      "waitAfterName": "Wait 0.5 s only when HIVE camera is present"
    },
    {
      "id": "blue-park",
      "kind": "atomic",
      "name": "Park in the loading zone at (128.5,35.973)",
      "endPoint": {
        "x": 128.5,
        "y": 35.973,
        "name": "Loading zone park"
      },
      "controlPoints": [
        {
          "x": 128.5,
          "y": 20.5
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 185,
        "endDeg": 270
      },
      "color": "#22c55e",
      "locked": false
    }
  ],
  "shapes": [],
  "sequence": [
    {
      "kind": "path",
      "lineId": "blue-preload-shot"
    },
    {
      "kind": "path",
      "lineId": "blue-clear-wall"
    },
    {
      "kind": "path",
      "lineId": "blue-to-garden"
    },
    {
      "kind": "path",
      "lineId": "blue-into-garden"
    },
    {
      "kind": "path",
      "lineId": "blue-garden-to-far"
    },
    {
      "kind": "path",
      "lineId": "blue-turn-to-flower"
    },
    {
      "kind": "path",
      "lineId": "blue-into-flower"
    },
    {
      "kind": "path",
      "lineId": "blue-raise-flower-arm"
    },
    {
      "kind": "path",
      "lineId": "blue-flower-to-far"
    },
    {
      "kind": "path",
      "lineId": "blue-hive-watch"
    },
    {
      "kind": "path",
      "lineId": "blue-park"
    }
  ],
  "activePaths": [
    "blue-preload-shot",
    "blue-clear-wall",
    "blue-to-garden",
    "blue-into-garden",
    "blue-garden-to-far",
    "blue-turn-to-flower",
    "blue-into-flower",
    "blue-raise-flower-arm",
    "blue-flower-to-far",
    "blue-hive-watch",
    "blue-park"
  ],
  "fieldPoints": [],
  "settings": {
    "xVelocity": 40,
    "yVelocity": 40,
    "aVelocity": 3.141592653589793,
    "kFriction": 0.1,
    "rWidth": 17.625,
    "rHeight": 17.625,
    "safetyMargin": 1,
    "maxVelocity": 45,
    "maxAcceleration": 30,
    "maxDeceleration": 35,
    "fieldMap": "biobuzz.webp",
    "showGhostPaths": false,
    "showOnionLayers": true,
    "onionLayerSpacing": 6,
    "onionColor": "#3b82f6",
    "showHeadingArrow": true,
    "showCurrentTValue": false,
    "pathOpacity": 1
  }
}
