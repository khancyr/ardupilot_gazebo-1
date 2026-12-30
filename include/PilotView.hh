/*
   Copyright (C) 2026 ArduPilot.org

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU Lesser General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU Lesser General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#ifndef PILOTVIEW_HH_
#define PILOTVIEW_HH_

#include <memory>

#include <gz/gui/Plugin.hh>

namespace gz {
namespace gui {
namespace plugins {

/// \brief Watch aircraft from the ground, as their radio control pilot does.
///
/// The camera of the 3D view stands still, turns to keep the aircraft in the
/// middle, and zooms so that they keep about the same size however far they
/// are. With several aircraft it frames all of them.
///
/// ## Parameters
///
/// - `<target>` name of a model to watch. Repeat it for several; names that
///   are not in the world are ignored.
/// - `<position>` where the pilot's eyes are, in the world, in meters.
///   Default: 0 0 1.7.
/// - `<width>` width of the view around the aircraft, in meters. Default 25.
/// - `<min_fov>` and `<max_fov>` limits of the zoom, as a horizontal field of
///   view in degrees. Default 3 and 60. Set both the same for no zoom.
/// - `<smoothing>` how long the eyes take to follow, in seconds. Default 0.1.
class PilotView : public Plugin
{
  Q_OBJECT

  /// \brief Whether the camera is the pilot's. If not, it is free.
  Q_PROPERTY(bool active READ Active WRITE SetActive NOTIFY ActiveChanged)

  /// \brief Width of the view around the aircraft, in meters
  Q_PROPERTY(double width READ Width WRITE SetWidth NOTIFY WidthChanged)

  /// \brief Constructor
  public: PilotView();

  /// \brief Destructor
  public: ~PilotView() override;

  // Documentation inherited
  public: void LoadConfig(const tinyxml2::XMLElement *_pluginElem) override;

  /// \brief Whether the camera is the pilot's
  public: bool Active() const;

  /// \brief Take the camera, or set it free
  public: void SetActive(bool _active);

  /// \brief Width of the view around the aircraft, in meters
  public: double Width() const;

  /// \brief Set the width of the view around the aircraft, in meters
  public: void SetWidth(double _width);

  /// \brief The camera was taken or set free
  signals: void ActiveChanged();

  /// \brief The width of the view changed
  signals: void WidthChanged();

  // Documentation inherited
  protected: bool eventFilter(QObject *_obj, QEvent *_event) override;

  /// \internal
  /// \brief Private implementation
  private: class Impl;
  private: std::unique_ptr<Impl> impl;
};

}  // namespace plugins
}  // namespace gui
}  // namespace gz

#endif  // PILOTVIEW_HH_
