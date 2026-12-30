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

#include "PilotView.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <variant>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/math/Angle.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>

namespace gz {
namespace gui {
namespace plugins {

/////////////////////////////////////////////////
class PilotView::Impl
{
  /// \brief Find the camera of the 3D view
  public: void FindCamera();

  /// \brief Point and zoom the camera. Called on the rendering thread.
  public: void OnRender();

  /// \brief Protects the members the window also uses
  public: mutable std::mutex mutex;

  /// \brief Whether the camera is the pilot's
  public: bool active{true};

  /// \brief Width of the view around the aircraft, in meters
  public: double width{25.0};

  /// \brief Names of the models to watch
  public: std::vector<std::string> targets;

  /// \brief The pilot's eyes, in the world
  public: math::Vector3d position{0.0, 0.0, 1.7};

  /// \brief Smallest horizontal field of view
  public: math::Angle minFov{GZ_DTOR(3.0)};

  /// \brief Largest horizontal field of view
  public: math::Angle maxFov{GZ_DTOR(60.0)};

  /// \brief Time constant of the pilot's gaze, in seconds
  public: double smoothing{0.1};

  /// \brief Camera of the 3D view
  public: rendering::CameraPtr camera;

  /// \brief Field of view of the camera before this plugin took it
  public: std::optional<math::Angle> freeFov;

  /// \brief Point the pilot looks at. Not set until there is an aircraft.
  public: std::optional<math::Vector3d> gaze;

  /// \brief Width the pilot looks at, smoothed, in meters
  public: double gazeWidth{0.0};

  /// \brief When the camera last moved
  public: std::chrono::steady_clock::time_point lastRender;
};

/////////////////////////////////////////////////
void PilotView::Impl::FindCamera()
{
  auto scene = rendering::sceneFromFirstRenderEngine();
  if (!scene)
  {
    return;
  }
  for (unsigned int i = 0; i < scene->NodeCount(); ++i)
  {
    auto candidate = std::dynamic_pointer_cast<rendering::Camera>(
        scene->NodeByIndex(i));
    if (!candidate)
    {
      continue;
    }
    const auto data = candidate->UserData("user-camera");
    const bool *isUserCamera = std::get_if<bool>(&data);
    if (isUserCamera && *isUserCamera)
    {
      this->camera = candidate;
      return;
    }
  }
}

/////////////////////////////////////////////////
void PilotView::Impl::OnRender()
{
  std::lock_guard<std::mutex> lock(this->mutex);

  if (!this->camera)
  {
    this->FindCamera();
    if (!this->camera)
    {
      return;
    }
  }

  if (!this->active)
  {
    if (this->freeFov)
    {
      this->camera->SetHFOV(*this->freeFov);
      this->freeFov.reset();
      this->gaze.reset();
    }
    return;
  }

  // Look at the middle of the aircraft
  std::vector<math::Vector3d> aircraft;
  math::Vector3d middle;
  for (const auto &name : this->targets)
  {
    if (auto node = this->camera->Scene()->NodeByName(name))
    {
      aircraft.push_back(node->WorldPose().Pos());
      middle += aircraft.back();
    }
  }
  if (aircraft.empty())
  {
    return;
  }
  middle /= static_cast<double>(aircraft.size());

  // Leave some room around them when they are far from each other
  double wanted = this->width;
  for (const auto &point : aircraft)
  {
    wanted = std::max(wanted, 3.0 * point.Distance(middle));
  }

  const auto now = std::chrono::steady_clock::now();
  if (!this->gaze)
  {
    this->gaze = middle;
    this->gazeWidth = wanted;
    this->freeFov = this->camera->HFOV();
  }
  else
  {
    const double dt =
        std::chrono::duration<double>(now - this->lastRender).count();
    // Eyes follow faster than they zoom
    auto share = [dt](double _time)
    {
      return _time > 0.0 ? 1.0 - std::exp(-dt / _time) : 1.0;
    };
    *this->gaze += (middle - *this->gaze) * share(this->smoothing);
    this->gazeWidth +=
        (wanted - this->gazeWidth) * share(5.0 * this->smoothing);
  }
  this->lastRender = now;

  const auto sight = *this->gaze - this->position;
  const double ground = std::hypot(sight.X(), sight.Y());
  this->camera->SetWorldPosition(this->position);
  this->camera->SetWorldRotation(math::Quaterniond(
      0.0, -std::atan2(sight.Z(), ground), std::atan2(sight.Y(), sight.X())));

  const double fov = 2.0 * std::atan2(0.5 * this->gazeWidth, sight.Length());
  this->camera->SetHFOV(math::Angle(
      std::clamp(fov, this->minFov.Radian(), this->maxFov.Radian())));
}

/////////////////////////////////////////////////
PilotView::PilotView()
  : impl(std::make_unique<Impl>())
{
}

/////////////////////////////////////////////////
PilotView::~PilotView() = default;

/////////////////////////////////////////////////
void PilotView::LoadConfig(const tinyxml2::XMLElement *_pluginElem)
{
  if (this->title.empty())
  {
    this->title = "Pilot view";
  }

  if (_pluginElem)
  {
    std::lock_guard<std::mutex> lock(this->impl->mutex);

    for (auto elem = _pluginElem->FirstChildElement("target"); elem;
        elem = elem->NextSiblingElement("target"))
    {
      if (elem->GetText())
      {
        this->impl->targets.push_back(elem->GetText());
      }
    }

    auto elem = _pluginElem->FirstChildElement("position");
    if (elem && elem->GetText())
    {
      std::istringstream text(elem->GetText());
      math::Vector3d position;
      text >> position;
      if (text.fail())
      {
        gzerr << "[PilotView] <position> must be three numbers, got ["
              << elem->GetText() << "]. Using ["
              << this->impl->position << "].\n";
      }
      else
      {
        this->impl->position = position;
      }
    }

    auto read = [_pluginElem](const char *_name, double _default,
        double _min, double _max)
    {
      double value = _default;
      auto child = _pluginElem->FirstChildElement(_name);
      if (child && (child->QueryDoubleText(&value) != tinyxml2::XML_SUCCESS
          || !(value >= _min && value <= _max)))
      {
        gzerr << "[PilotView] <" << _name << "> must be from " << _min
              << " to " << _max << ". Using [" << _default << "].\n";
        value = _default;
      }
      return value;
    };
    this->impl->width = read("width", this->impl->width, 1.0, 1000.0);
    this->impl->smoothing = read("smoothing", this->impl->smoothing, 0.0, 5.0);
    const double maxFov =
        read("max_fov", this->impl->maxFov.Degree(), 1.0, 120.0);
    const double minFov = read("min_fov",
        std::min(this->impl->minFov.Degree(), maxFov), 1.0, maxFov);
    this->impl->minFov.SetDegree(minFov);
    this->impl->maxFov.SetDegree(maxFov);
  }

  if (this->impl->targets.empty())
  {
    gzwarn << "[PilotView] No <target> to watch.\n";
  }

  App()->findChild<MainWindow *>()->installEventFilter(this);
}

/////////////////////////////////////////////////
bool PilotView::Active() const
{
  std::lock_guard<std::mutex> lock(this->impl->mutex);
  return this->impl->active;
}

/////////////////////////////////////////////////
void PilotView::SetActive(bool _active)
{
  {
    std::lock_guard<std::mutex> lock(this->impl->mutex);
    this->impl->active = _active;
  }
  emit this->ActiveChanged();
}

/////////////////////////////////////////////////
double PilotView::Width() const
{
  std::lock_guard<std::mutex> lock(this->impl->mutex);
  return this->impl->width;
}

/////////////////////////////////////////////////
void PilotView::SetWidth(double _width)
{
  {
    std::lock_guard<std::mutex> lock(this->impl->mutex);
    this->impl->width = _width;
  }
  emit this->WidthChanged();
}

/////////////////////////////////////////////////
bool PilotView::eventFilter(QObject *_obj, QEvent *_event)
{
  if (_event->type() == events::Render::kType)
  {
    this->impl->OnRender();
  }
  return QObject::eventFilter(_obj, _event);
}

}  // namespace plugins
}  // namespace gui
}  // namespace gz

GZ_ADD_PLUGIN(gz::gui::plugins::PilotView,
              gz::gui::Plugin)
