import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtLocation
import QtPositioning
import Qt5Compat.GraphicalEffects


ApplicationWindow {
    id: appWin
    property real heading: 0
    property var jetPos: QtPositioning.coordinate(0.00, 0.00)
    property var wind: {
        direction: null
        speed: 0
    }

    width: 1000
    height: 630
    visible: true

    Plugin {
        id: osmPlugin
        name: "osm"
    }

    RowLayout {
        anchors.fill: parent

        ColumnLayout {
            Map {
                id: map
                // In a Layout-managed item, avoid anchors; use Layout props instead
                Layout.fillWidth: true
                Layout.fillHeight: true
                copyrightsVisible: false
                plugin: osmPlugin
                center: QtPositioning.coordinate(56.88614457563706, 24.20416950429917)
                activeMapType: supportedMapTypes[MapType.TerrainMap]
                zoomLevel: 10

                MapQuickItem {
                    id: marker
                    objectName: "marker"
                    transform: Rotation { origin.x: jetIcon.width / 2; origin.y: jetIcon.height / 2; angle: appWin.heading}

                    sourceItem: Item {
                        Image {
                            id: jetIcon
                            anchors.centerIn: parent.Center
                            source: "images/jet.png"
                        }

                        ColorOverlay {
                            anchors.fill: jetIcon
                            anchors.centerIn: parent.Center
                            source: jetIcon
                            color: "#AAFF0000"
                        }
                    }

                    coordinate: appWin.jetPos
                    anchorPoint.x: jetIcon.width / 2
                    anchorPoint.y: jetIcon.height / 2
                }

                onZoomLevelChanged: {
                    marker.coordinate = appWin.jetPos
                }

                onCenterChanged: {
                    marker.coordinate = appWin.jetPos
                }

                // Qt 6 leaves panning and zooming to the application
                DragHandler {
                    target: null
                    onTranslationChanged: (delta) => map.pan(-delta.x, -delta.y)
                }

                WheelHandler {
                    acceptedDevices: PointerDevice.Mouse | PointerDevice.TouchPad
                    onWheel: (event) => {
                        const pos = point.position
                        const coordinate = map.toCoordinate(pos)
                        map.zoomLevel += event.angleDelta.y / 960
                        map.alignCoordinateToPoint(coordinate, pos)
                    }
                }

                PinchHandler {
                    property var startCoordinate

                    target: null
                    grabPermissions: PointerHandler.TakeOverForbidden
                    onActiveChanged: if (active) {
                        startCoordinate = map.toCoordinate(centroid.position)
                    }
                    onScaleChanged: (delta) => {
                        map.zoomLevel += Math.log2(delta)
                        map.alignCoordinateToPoint(startCoordinate, centroid.position)
                    }
                }

                MouseArea {
                    property var forcePos

                    anchors.fill: parent
                    acceptedButtons: Qt.LeftButton | Qt.RightButton
                    onPressed: (mouse) => {
                        if (mouse.button & Qt.RightButton) {
                        } else if (mouse.button & Qt.LeftButton) {
                            forcePos = map.toCoordinate(Qt.point(mouse.x, mouse.y))
                            locator.forceLocation(forcePos.latitude.toString(), forcePos.longitude.toString())
                        }
                    }
                }
            }

//            Column {
//                id: textColumn
//                width: 200
//                height: 400
//
//                Text {
//                    id: posLatitudeText
//                    text: qsTr("Latitude: " + jetPos.latitude.toString())
//                    font.pixelSize: 12
//                }
//
//                Text {
//                    id: posLongitudeText
//                    text: qsTr("Longitude: " + jetPos.longitude.toString())
//                    font.pixelSize: 12
//                }
//            }
        }
        ColumnLayout {
            Rectangle {
                color: "plum"
                Layout.minimumWidth: 200
                Layout.preferredWidth: 200
                Layout.fillHeight: true
                Text {
                    anchors.centerIn: parent
                    text: parent.width + "x" + parent.height
                }
            }
            Label {
                text: "PID settings"
            }
            Label {
                text: "kP"
            }
            SpinBox {
                id: pid_kp
                editable: true
                from: 0
                to: 100000

                property int decimals: 5
                property real realValue: value / 100000

                textFromValue: function(value, locale) {
                    return Number(value / 100000).toLocaleString(locale, "f", pid_kp.decimals)
                }

                valueFromText: function(text, locale) {
                    return Number.fromLocaleString(locale, text) * 100000
                }
            }
            Label {
                text: "kI"
            }
            SpinBox {
                id: pid_ki
                editable: true
                from: 0
                to: 100000

                property int decimals: 5
                property real realValue: value / 100000

                textFromValue: function(value, locale) {
                    return Number(value / 100000).toLocaleString(locale, "f", pid_kp.decimals)
                }

                valueFromText: function(text, locale) {
                    return Number.fromLocaleString(locale, text) * 100000
                }
            }
            Label {
                text: "kD"
            }
            SpinBox {
                id: pid_kd
                editable: true
                from: 0
                to: 100000

                property int decimals: 5
                property real realValue: value / 100000

                textFromValue: function(value, locale) {
                    return Number(value / 100000).toLocaleString(locale, "f", pid_kp.decimals)
                }

                valueFromText: function(text, locale) {
                    return Number.fromLocaleString(locale, text) * 100000
                }
            }
            Button {
                text: "Send"
                onClicked: pidManager.forcePID(pid_kp.realValue, pid_ki.realValue, pid_kd.realValue)
            }
        }
    }

    Timer {
        id: locationUpdateTimer
        interval: 10
        repeat: true
        running: true
        triggeredOnStart: true
        onTriggered: locator.setLocation(0, 0)
    }

    Connections {
        target: locator
        function onLocationUpdate(lat, lng, heading) {
            appWin.heading = heading
            appWin.jetPos = QtPositioning.coordinate(lat, lng)
            marker.coordinate = appWin.jetPos
        }
    }
}
