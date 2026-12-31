import QtQuick 2.9
import QtQuick.Controls 2.1
import QtQuick.Layouts 1.3

ColumnLayout {
  // The plugin: gz-gui 10 (Jetty) adds the underscore to its name
  readonly property var pilot:
      typeof _PilotView !== "undefined" ? _PilotView : PilotView

  Layout.minimumWidth: 250
  Layout.minimumHeight: 100
  anchors.fill: parent
  anchors.margins: 5

  CheckBox {
    text: qsTr("Watch from the ground")
    checked: pilot.active
    onToggled: pilot.active = checked
  }

  RowLayout {
    enabled: pilot.active
    Label {
      text: qsTr("Zoom")
      Layout.leftMargin: 10
    }
    Slider {
      Layout.fillWidth: true
      // To the right, a narrower view: closer
      from: -100
      to: -8
      value: -pilot.width
      onMoved: pilot.width = -value
    }
  }
}
