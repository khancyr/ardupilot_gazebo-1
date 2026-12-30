import QtQuick 2.9
import QtQuick.Controls 2.1
import QtQuick.Layouts 1.3

ColumnLayout {
  Layout.minimumWidth: 250
  Layout.minimumHeight: 100
  anchors.fill: parent
  anchors.margins: 5

  CheckBox {
    text: qsTr("Watch from the ground")
    checked: PilotView.active
    onToggled: PilotView.active = checked
  }

  RowLayout {
    enabled: PilotView.active
    Label {
      text: qsTr("Zoom")
      Layout.leftMargin: 10
    }
    Slider {
      Layout.fillWidth: true
      // To the right, a narrower view: closer
      from: -100
      to: -8
      value: -PilotView.width
      onMoved: PilotView.width = -value
    }
  }
}
