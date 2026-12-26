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
      "id": "blue-turn-garden",
      "kind": "atomic",
      "name": "Turn left in place to heading 180 toward garden",
      "endPoint": {
        "x": 88.5,
        "y": 127.5,
        "name": "Turn at wall-clear point"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 0
      },
      "color": "#eab308",
      "locked": false
    },
    {
      "id": "blue-to-garden",
      "kind": "atomic",
      "name": "To garden (curve after wall-clear and turn)",
      "endPoint": {
        "x": 113.7145,
        "y": 129.0798,
        "name": "Garden lineup"
      },
      "controlPoints": [
        {
          "x": 86.6014,
          "y": 112.577
        },
        {
          "x": 109.7698,
          "y": 122.452
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 0,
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
        "x": 129.5,
        "y": 127.5,
        "name": "Garden pickup (12,14; clear of wall)"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 0,
        "endDeg": 0
      },
      "color": "#f97316",
      "locked": false,
      "waitAfterMs": 300,
      "waitAfterName": "Garden dwell, intake ON (0.3 s)"
    },
    {
      "id": "blue-garden-to-far",
      "kind": "atomic",
      "name": "Garden to far spot (curve)",
      "endPoint": {
        "x": 94.2,
        "y": 23.5,
        "name": "Far HIVE shot spot"
      },
      "controlPoints": [
        {
          "x": 107.5,
          "y": 111.5
        },
        {
          "x": 125.5,
          "y": 41.5
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 0,
        "endDeg": 105
      },
      "color": "#f97316",
      "locked": false,
      "waitAfterMs": 2500,
      "waitAfterName": "SHOOT garden load at 1675 RPM (2.0 s feed), then lower flower arm (0.5 s)"
    },
    {
      "id": "blue-into-flower",
      "kind": "atomic",
      "name": "Into rear flower (intake ON; arm down)",
      "endPoint": {
        "x": 94.2,
        "y": 13.0,
        "name": "Rear flower pickup"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 105,
        "endDeg": 270
      },
      "color": "#a855f7",
      "locked": false,
      "waitAfterMs": 900,
      "waitAfterName": "Flower dwell, intake ON (0.9 s)"
    },
    {
      "id": "blue-raise-flower-arm",
      "kind": "atomic",
      "name": "Raise rear flower arm in place",
      "endPoint": {
        "x": 94.2,
        "y": 13.0,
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
        "x": 94.2,
        "y": 23.5,
        "name": "Far HIVE shot spot"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 100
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
        "x": 94.2,
        "y": 23.5,
        "name": "Far spot; HIVE watch"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 100,
        "endDeg": 100
      },
      "color": "#eab308",
      "locked": false,
      "waitAfterMs": 500,
      "waitAfterName": "Wait 0.5 s only when HIVE camera is present"
    },
    {
      "id": "blue-park",
      "kind": "atomic",
      "name": "Park in the loading zone at (11.9421,105.527)",
      "endPoint": {
        "x": 129.5579,
        "y": 35.973,
        "name": "Loading zone park"
      },
      "controlPoints": [
        {
          "x": 111.5,
          "y": 29.5
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 100,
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
      "lineId": "blue-turn-garden"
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
    "blue-turn-garden",
    "blue-to-garden",
    "blue-into-garden",
    "blue-garden-to-far",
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
    "rWidth": 18,
    "rHeight": 18,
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
