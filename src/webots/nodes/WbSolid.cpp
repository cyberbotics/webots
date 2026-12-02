// Copyright 1996-2024 Cyberbotics Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "WbSolid.hpp"

#include "WbBox.hpp"
#include "WbCapsule.hpp"
#include "WbCylinder.hpp"
#include "WbDamping.hpp"
#include "WbField.hpp"
#include "WbGeometry.hpp"
#include "WbImmersionProperties.hpp"
#include "WbIndexedFaceSet.hpp"
#include "WbJoint.hpp"
#include "WbJointParameters.hpp"
#include "WbLog.hpp"
#include "WbMFNode.hpp"
#include "WbMFVector3.hpp"
#include "WbMassChecker.hpp"
#include "WbMathsUtilities.hpp"
#include "WbMatrix3.hpp"
#include "WbMatrix4.hpp"
#include "WbMatter.hpp"
#include "WbMotor.hpp"
#include "WbNodeOperations.hpp"
#include "WbNodeUtilities.hpp"
#include "WbOdeContact.hpp"
#include "WbOdeContext.hpp"
#include "WbOdeGeomData.hpp"
#include "WbPhysics.hpp"
#include "WbPlane.hpp"
#include "WbPropeller.hpp"
#include "WbResizeManipulator.hpp"
#include "WbRobot.hpp"
#include "WbRotation.hpp"
#include "WbSimulationState.hpp"
#include "WbSlot.hpp"
#include "WbSolidMerger.hpp"
#include "WbSolidReference.hpp"
#include "WbSphere.hpp"
#include "WbSupportPolygonRepresentation.hpp"
#include "WbToken.hpp"
#include "WbTokenizer.hpp"
#include "WbVector4.hpp"
#include "WbViewpoint.hpp"
#include "WbVrmlNodeUtilities.hpp"
#include "WbWorld.hpp"
#include "WbWorldInfo.hpp"
#include "WbWrenRenderingContext.hpp"
#include "WbWrenShaders.hpp"

#include <wren/config.h>
#include <wren/material.h>
#include <wren/node.h>
#include <wren/renderable.h>
#include <wren/scene.h>
#include <wren/static_mesh.h>
#include <wren/transform.h>

#include <ode/fluid_dynamics/ode_fluid_dynamics.h>

#include <QtCore/QQueue>
#include <QtCore/QRegularExpression>
#include <QtCore/QStringList>
#include <QtCore/QVector>

using namespace WbHiddenKinematicParameters;
using namespace WbSolidUtilities;
using namespace std;

const double WbSolid::MASS_ZERO_THRESHOLD = 1e-10;
const double REFERENCE_DENSITY = 1000.0;

QList<const WbSolid *> WbSolid::cSolids;
int WbSolid::cApplyingHiddenKinematicParameters = 0;

namespace {
  struct ScopedCounterGuard {
    explicit ScopedCounterGuard(int &counter, bool active = true) : mCounter(counter), mActive(active) {
      if (mActive)
        ++mCounter;
    }
    ~ScopedCounterGuard() {
      if (mActive)
        --mCounter;
    }
    int &mCounter;
    const bool mActive;
  };
}  // namespace

void WbSolid::init() {
  // ODE stuff
  mJoint = NULL;
  mOdeMass = NULL;
  mMassAroundCoM = NULL;
  mReferenceMass = NULL;

  // Webots physics data
  mGlobalMass = 0.0;
  mGlobalVolume = 0.0;
  mGlobalCenterOfMass = WbVector3();
  mCenterOfMass = WbVector3();

  // Flags
  mWasSleeping = false;
  mBoundingObjectHasChanged = false;
  mSelected = false;
  mHasSearchedRobot = false;
  mHasExtractedContactPoints = false;
  mUseInertiaMatrix = false;
  mIsPermanentlyKinematic = false;
  mIsKinematic = false;
  mUpdatedInStep = false;
  mResetPhysicsInStep = false;
  mKinematicWarningPrinted = false;
  mHasDynamicSolidDescendant = false;
  mNameClashResolved = false;

  // Merger
  mSolidMerger = NULL;
  mMergerIsSet = false;

  // Support polygon representation
  mY = numeric_limits<double>::max();
  mSupportPolygon = WbPolygon();
  mSupportPolygonNeedsUpdate = false;
  mSupportPolygonRepresentationIsEnabled = false;
  mSupportPolygonRepresentation = NULL;

  // Center of mass representation
  mCenterOfMassTransform = NULL;
  mCenterOfMassMaterial = NULL;
  mCenterOfMassMesh = NULL;
  mCenterOfMassRenderable = NULL;

  // Global center of mass representation
  mGlobalCenterOfMassRepresentationIsEnabled = false;
  mGlobalCenterOfMassTransform = NULL;
  mGlobalCenterOfMassMaterial = NULL;
  mGlobalCenterOfMassMesh = NULL;
  mGlobalCenterOfMassRenderable = NULL;

  // Center of buoyancy representation
  mCenterOfBuoyancyRepresentationIsEnabled = false;
  mHasExtractedImmersions = false;
  mCenterOfBuoyancyTransform = NULL;
  mCenterOfBuoyancyMaterial = NULL;
  mCenterOfBuoyancyRenderable = NULL;

  // user fields
  mContactMaterial = findSFString("contactMaterial");
  mImmersionProperties = findMFNode("immersionProperties");
  mBoundingObject = findSFNode("boundingObject");
  mPhysics = findSFNode("physics");
  mRadarCrossSection = findSFDouble("radarCrossSection");
  mRecognitionColors = findMFColor("recognitionColors");

  // hidden fields
  mLinearVelocity = findSFVector3("linearVelocity");
  mAngularVelocity = findSFVector3("angularVelocity");

  if (mLinearVelocity && mAngularVelocity) {
    updateIsLinearVelocityNull();
    updateIsAngularVelocityNull();
    connect(mLinearVelocity, &WbSFVector3::changed, this, &WbSolid::updateIsLinearVelocityNull);
    connect(mAngularVelocity, &WbSFVector3::changed, this, &WbSolid::updateIsAngularVelocityNull);
  }

  mOriginalHiddenKinematicParameters = NULL;
}

WbSolid::WbSolid(WbTokenizer *tokenizer) : WbMatter("Solid", tokenizer) {
  init();
}

WbSolid::WbSolid(const WbSolid &other) : WbMatter(other) {
  init();
}

WbSolid::WbSolid(const WbNode &other) : WbMatter(other) {
  init();
}

WbSolid::WbSolid(const QString &modelName, WbTokenizer *tokenizer) : WbMatter(modelName, tokenizer) {
  init();
}

WbSolid::~WbSolid() {
  if (mRadarCrossSection->value() > 0.0)
    WbWorld::instance()->removeRadarTarget(this);

  if (!mRecognitionColors->isEmpty())
    WbWorld::instance()->removeCameraRecognitionObject(this);

  qDeleteAll(mHiddenKinematicParametersMap);
  mHiddenKinematicParametersMap.clear();
  // May still be allocated if finalization was canceled before postFinalize() or after reset() re-applies hidden parameters.
  delete mOriginalHiddenKinematicParameters;
  mOriginalHiddenKinematicParameters = NULL;

  cSolids.removeAll(this);

  // Cleanup WREN
  if (areWrenObjectsInitialized()) {
    // Center of mass
    wr_node_delete(WR_NODE(mCenterOfMassTransform));
    wr_node_delete(WR_NODE(mCenterOfMassRenderable));
    wr_material_delete(mCenterOfMassMaterial);
    wr_static_mesh_delete(mCenterOfMassMesh);

    // Global center of mass
    wr_node_delete(WR_NODE(mGlobalCenterOfMassTransform));
    wr_node_delete(WR_NODE(mGlobalCenterOfMassRenderable));
    wr_material_delete(mGlobalCenterOfMassMaterial);
    wr_static_mesh_delete(mGlobalCenterOfMassMesh);

    // Center of buoyancy
    wr_node_delete(WR_NODE(mCenterOfBuoyancyTransform));
    wr_node_delete(WR_NODE(mCenterOfBuoyancyRenderable));
    wr_material_delete(mCenterOfBuoyancyMaterial);
  }

  delete mSupportPolygonRepresentation;
  mSupportPolygonRepresentation = NULL;

  if (isSolidMerger())
    delete mSolidMerger.data();

  if (!mSolidMerger.isNull())
    mSolidMerger->removeSolid(this);

  // cleanup ODE
  delete mReferenceMass;
  mReferenceMass = NULL;
  delete mOdeMass;
  mOdeMass = NULL;
  delete mMassAroundCoM;
  mMassAroundCoM = NULL;
  if (mJoint)
    dJointDestroy(mJoint);
  mJoint = NULL;

  // disconnecting descendants
  foreach (const WbSolid *const solid, mSolidChildren)
    disconnect(solid, &WbSolid::destroyed, this, 0);
}

void WbSolid::deleteAllSolids() {
  foreach (WbSolid *const solid, mSolidChildren)
    WbNodeOperations::instance()->deleteNode(solid);
  mSolidChildren.clear();
}

void WbSolid::validateProtoNode() {
  if (isProtoInstance()) {
    bool checkTranslation = !isTranslationFieldVisible();
    bool checkRotation = !isRotationFieldVisible();
    if (!(checkTranslation || checkRotation))
      return;

    foreach (const WbField *parameter, parameters()) {
      if (checkTranslation && parameter->name() == "translation" && parameter->isTemplateRegenerator()) {
        parsingWarn(tr("template regenerator field named 'translation' found. "
                       "It is recommended not to use template statements to update the top Solid 'translation' field"));
        checkTranslation = false;
      } else if (checkRotation && parameter->name() == "rotation" && parameter->isTemplateRegenerator()) {
        parsingWarn(tr("template regenerator field named 'rotation' found. "
                       "It is recommended not to use template statements to update the top Solid 'rotation' field"));
        checkTranslation = false;
      }

      if (!(checkTranslation || checkRotation))
        break;
    }
  }
}

void WbSolid::downloadAssets() {
  WbGroup::downloadAssets();
  if (boundingObject())
    boundingObject()->downloadAssets();
}

void WbSolid::preFinalize() {
  mHasNoSolidAncestor = false;

  cSolids << this;

  updateChildren();

  WbMatter::preFinalize();

  if (physics())
    physics()->preFinalize();
  else
    mIsKinematic = true;

  if (mBoundingObject->value())
    boundingObject()->preFinalize();

  assert(mImmersionProperties);
  WbMFNode::Iterator it(*mImmersionProperties);
  while (it.hasNext()) {
    WbBaseNode *const ip = static_cast<WbImmersionProperties *>(it.next());
    ip->preFinalize();
  }

  setMatrixNeedUpdate();  // force the matrix update after the first ode update

  // needed to be done before createOdeObjects
  // because of the SolidMerger
  mOdeMass = new dMass;  // stores inertia and CoM relative to solid center in the local frame coordinates
  dMassSetZero(mOdeMass);
  mMassAroundCoM = new dMass;  // stores inertia and CoM relative to solid center in the local frame coordinates
  dMassSetZero(mMassAroundCoM);
  mReferenceMass = new dMass;
  dMassSetZero(mReferenceMass);
  mIsPermanentlyKinematic = WbSolidUtilities::isPermanentlyKinematic(this);  // cached because it can't be called in destructor
  if (mIsPermanentlyKinematic)
    mIsKinematic = true;

  // Overwrites loaded values with hidden field and hidden parameter values (translation, rotation, joint position), reads
  // initial velocities
  if (isProtoInstance() && !isNestedProtoNode()) {
    int counter = 0;
    if (!restoreHiddenKinematicParameters(mHiddenKinematicParametersMap, counter)) {
      bool success = resetHiddenKinematicParameters();
      if (success)
        WbLog::instance()->warning(tr("PROTO '%1' changed after this world was saved:\n"
                                      "hidden parameters have been automatically reset.\n\n"
                                      "Please save the current world to get rid of this message.")
                                     .arg(modelName()),
                                   true);
      else
        WbLog::instance()->warning(tr("PROTO '%1' changed after this world was saved:\n"
                                      "hidden parameters cannot be loaded correctly.\n\n"
                                      "Please save the current world to get rid of this message.")
                                     .arg(modelName()),
                                   true);
      qDeleteAll(mHiddenKinematicParametersMap);
      mHiddenKinematicParametersMap.clear();
    }
  }

  if (nodeType() != WB_NODE_TOUCH_SENSOR && nodeType() != WB_NODE_VACUUM_GRIPPER && mBoundingObject->value() &&
      mPhysics->value() == NULL && mJointParents.size() == 0 && upperSolid() && upperSolid()->physics())
    parsingWarn(tr("As 'physics' is set to NULL, collisions will have no effect."));
}

bool WbSolid::restoreHiddenKinematicParameters(const HiddenKinematicParametersMap &map, int &counter) {
  if (!applyHiddenKinematicParameters(map.value(counter, NULL), true))
    return false;

  ++counter;

  foreach (WbSolid *const solid, mSolidChildren) {
    if (!solid->restoreHiddenKinematicParameters(map, counter))
      return false;
  }

  return true;
}

bool WbSolid::resetHiddenKinematicParameters() {
  foreach (WbSolid *const solid, mSolidChildren) {
    if (!solid->resetHiddenKinematicParameters())
      return false;
  }

  if (mOriginalHiddenKinematicParameters)
    return applyHiddenKinematicParameters(mOriginalHiddenKinematicParameters, false);

  return true;
}

bool WbSolid::applyHiddenKinematicParameters(const HiddenKinematicParameters *hkp, bool backupPrevious) {
  if (!hkp)
    return true;

  const PositionMap *const m = hkp->positions();
  if (m) {
    const PositionMap::const_iterator end = m->constEnd();
    for (PositionMap::const_iterator i = m->constBegin(); i != end; ++i) {
      const int jointIndex = i.key();
      if (!i.value() || jointIndex < 0 || jointIndex >= mJointChildren.length() ||
          !dynamic_cast<WbJoint *>(mJointChildren.at(jointIndex)))
        return false;
    }
  }

  const ScopedCounterGuard applyingGuard(cApplyingHiddenKinematicParameters);

  const WbVector3 *const t = hkp->translation();
  const WbRotation *const r = hkp->rotation();
  const WbVector3 *const l = hkp->linearVelocity();
  const WbVector3 *const a = hkp->angularVelocity();
  HiddenKinematicParameters *previousHkp = NULL;
  if (backupPrevious && (t || r || (m && !m->isEmpty()) || l || a))
    previousHkp = new HiddenKinematicParameters();

  if (t) {
    if (previousHkp) {
      const WbVector3 &prevT = translation();
      previousHkp->createTranslation(prevT.x(), prevT.y(), prevT.z());
    }
    WbPose::setTranslation(*t);
  }

  if (r) {
    if (previousHkp) {
      const WbRotation &prevR = rotation();
      previousHkp->createRotation(prevR.x(), prevR.y(), prevR.z(), prevR.angle());
    }
    WbPose::setRotation(*r);
  }

  if (m) {
    const PositionMap::const_iterator end = m->constEnd();
    for (PositionMap::const_iterator i = m->constBegin(); i != end; ++i) {
      const WbVector3 *const p = i.value();
      const int jointIndex = i.key();
      WbJoint *const j = static_cast<WbJoint *>(mJointChildren.at(jointIndex));

      if (previousHkp) {
        WbVector3 v(NAN, NAN, NAN);
        const WbJointParameters *const param1 = j->parameters();
        if (param1)
          v[0] = j->position();
        const WbJointParameters *const param2 = j->parameters2();
        if (param2)
          v[1] = j->position(2);
        const WbJointParameters *const param3 = j->parameters3();
        if (param3)
          v[2] = j->position(3);
        previousHkp->insertPositions(jointIndex, new WbVector3(v));
      }

      for (int k = 0; k < 3; ++k) {
        const double posk = (*p)[k];
        if (!std::isnan(posk))
          j->setPosition(posk, k + 1);
      }
    }
  }

  if (l) {
    if (previousHkp) {
      const WbVector3 &prevL = mLinearVelocity->value();
      previousHkp->createLinearVelocity(prevL.x(), prevL.y(), prevL.z());
    }
    mLinearVelocity->setValue(*l);
  }

  if (a) {
    if (previousHkp) {
      const WbVector3 &prevA = mAngularVelocity->value();
      previousHkp->createAngularVelocity(prevA.x(), prevA.y(), prevA.z());
    }
    mAngularVelocity->setValue(*a);
  }

  if (previousHkp) {
    delete mOriginalHiddenKinematicParameters;
    mOriginalHiddenKinematicParameters = previousHkp;
  }

  return true;
}

void WbSolid::postFinalize() {
  delete mOriginalHiddenKinematicParameters;
  mOriginalHiddenKinematicParameters = NULL;

  WbMatter::postFinalize();
  if (physics())
    physics()->postFinalize();

  WbMFNode::Iterator it(*mImmersionProperties);
  while (it.hasNext()) {
    WbBaseNode *const ip = static_cast<WbImmersionProperties *>(it.next());
    ip->postFinalize();
  }

  updateDynamicSolidDescendantFlag();

  connect(mTranslation, &WbSFVector3::changedByUser, this, &WbSolid::resetPhysicsIfRequired);
  connect(mRotation, &WbSFVector3::changedByUser, this, &WbSolid::resetPhysicsIfRequired);

  disconnectFieldNotification(rotationFieldValue());
  disconnectFieldNotification(translationFieldValue());
  connect(WbSimulationState::instance(), &WbSimulationState::modeChanged, this, &WbSolid::onSimulationModeChanged);
  connect(WbSimulationState::instance(), &WbSimulationState::renderingStateChanged, this, &WbSolid::onSimulationModeChanged);
  connect(this, &WbSolid::massPropertiesChanged, this, &WbSolid::displayWarning);
  connect(mPhysics, &WbSFNode::changed, this, &WbSolid::updatePhysics);
  connect(mRadarCrossSection, &WbSFDouble::changed, this, &WbSolid::updateRadarCrossSection);
  connect(mRecognitionColors, &WbMFColor::itemChanged, this, &WbSolid::updateRecognitionColors);
  connect(mRecognitionColors, &WbMFColor::itemRemoved, this, &WbSolid::updateRecognitionColors);
  connect(mRecognitionColors, &WbMFColor::itemInserted, this, &WbSolid::updateRecognitionColors);

  if (isTopSolid()) {
    updateGlobalCenterOfMass();
    updateGlobalVolume();
  }

  displayWarning();

  if (mRadarCrossSection->value() > 0.0)
    WbWorld::instance()->addRadarTarget(this);

  if (!mRecognitionColors->isEmpty())
    WbWorld::instance()->addCameraRecognitionObject(this);

  if (protoParameterNode()) {
    const QVector<WbNode *> nodes = protoParameterNode()->protoParameterNodeInstances();
    if (nodes.size() > 1 && nodes.at(0) == this)
      parsingWarn(tr("Solid node defined in PROTO field is used multiple times. "
                     "Webots doesn't fully support this because the multiple node instances cannot be identical."));
  }
}

void WbSolid::resolveNameClashIfNeeded(bool automaticallyChange, bool recursive, const QList<WbSolid *> &siblings,
                                       QSet<const QString> *topSolidNameSet) {
  const QString &warningText =
    tr("'name' field value should be unique: '%1' already used by a sibling Solid node.").arg(name());

  if (isProtoParameterNode() || siblings.isEmpty())
    return;

  if (topSolidNameSet && !automaticallyChange) {
    if (topSolidNameSet->contains(name()))
      parsingWarn(warningText);
    else
      topSolidNameSet->insert(name());
  } else {
    QList<int> indices;
    // extract name without index
    QRegularExpression re("(.+)\\(\\d+\\)$");
    QRegularExpressionMatch match = re.match(name());
    QString nameWithoutIndex(name());
    if (match.hasMatch())
      nameWithoutIndex = match.captured(1);

    // loop through sibling nodes
    const WbNode *parameterNode = protoParameterNode();
    while (parameterNode && parameterNode->protoParameterNode())
      parameterNode = parameterNode->protoParameterNode();
    const WbNode *visibleNode = parameterNode ? parameterNode : this;

    bool found = false;
    re.setPattern(QString("%1\\((\\d+)\\)").arg(QRegularExpression::escape(nameWithoutIndex)));
    foreach (const WbSolid *s, siblings) {
      if (!s || s == this)
        continue;

      const bool matchingName = s->name() == name();
      found |= matchingName;
      if (matchingName) {
        if (parameterNode != NULL) {
          // ensure that solid nodes doesn't refer to the same PROTO parameter node
          // otherwise we will loop forever
          const WbNode *otherParameterNode = s->protoParameterNode();
          while (otherParameterNode && otherParameterNode->protoParameterNode())
            otherParameterNode = otherParameterNode->protoParameterNode();
          if (otherParameterNode == parameterNode) {
            visibleNode->parsingWarn(
              warningText +
              tr(" A unique name cannot be automatically generated because the same PROTO parameter is used multiple times."));
            goto recursion;
          }
        }
      }
      match = re.match(s->name());
      if (match.hasMatch()) {
        indices << match.captured(1).toInt();
      }
    }

    if (found) {
      if (automaticallyChange) {
        WbField *nameField = findField("name", true);
        bool isTemplateRegenerator = false;
        while (nameField && !isTemplateRegenerator) {
          isTemplateRegenerator = WbNodeUtilities::isTemplateRegeneratorField(nameField);
          nameField = nameField->parameter();
        }
        if (isTemplateRegenerator)
          visibleNode->parsingWarn(
            warningText +
            tr(" A unique name cannot be automatically generated because 'name' is a template regenerator field."));
        else if (!WbVrmlNodeUtilities::isVisible(findField("name")))
          visibleNode->parsingWarn(warningText);
        else {
          // find first available index
          std::sort(indices.begin(), indices.end());
          int newIndex = 1;
          foreach (int i, indices) {
            if (i != newIndex)
              break;
            newIndex++;
          }
          const QString newName = QString("%1(%2)").arg(nameWithoutIndex).arg(newIndex);
          mNameClashResolved = true;
          mName->setValue(newName);
        }
      } else
        visibleNode->parsingWarn(warningText);
    }
  }

recursion:
  if (recursive) {
    QList<WbSolid *> solidChildrenList = mSolidChildren.toList();
    foreach (WbSolid *s, solidChildrenList)
      s->resolveNameClashIfNeeded(automaticallyChange, recursive, solidChildrenList, NULL);
  }
}

void WbSolid::updateName() {
  if (!mNameClashResolved) {
    const WbSolid *us = upperSolid();
    resolveNameClashIfNeeded(false, false, us ? us->solidChildren().toList() : WbWorld::instance()->topSolids(), NULL);
  } else
    // name field has just been updated in a previous call of resolveNameClashIfNeeded
    mNameClashResolved = false;
  WbMatter::updateName();
}

QString WbSolid::computeUniqueName() const {
  const WbSolid *solid = this;
  QString uniqueName;
  while (true) {
    QString name = solid->name();
    name.replace("\\", "\\\\");  // escape '\'
    name.replace(":", "\\:");    // escape ':'
    uniqueName.prepend(name);
    solid = solid->upperSolid();
    if (solid)
      uniqueName.prepend(":");
    else
      break;
  }
  return uniqueName;
}

WbSolid *WbSolid::findDescendantSolidFromUniqueName(QStringList &names) const {
  const WbSolid *solid = this;
  while (solid && !names.isEmpty()) {
    QString name = names.takeFirst();
    name.replace("\\:", ":");    // revert escape of ':'
    name.replace("\\\\", "\\");  // revert escape of '\'
    WbSolid *nextSolid = NULL;
    foreach (WbSolid *s, solid->mSolidChildren) {
      if (s->name() == name) {
        if (names.isEmpty())
          return s;
        nextSolid = s;
      }
    }
    solid = nextSolid;
  }
  return NULL;
}

WbSolid *WbSolid::findSolidFromUniqueName(const QString &name) {
  // Solid names joined by ':'
  QStringList names = splitUniqueNamesByEscapedPattern(name, ":");
  QString topName = names.takeFirst();
  topName.replace("\\:", ":");    // revert escape of ':'
  topName.replace("\\\\", "\\");  // revert escape of '\'
  foreach (WbSolid *solid, WbWorld::instance()->topSolids()) {
    if (solid->name() == topName)
      return names.isEmpty() ? solid : solid->findDescendantSolidFromUniqueName(names);
  }
  return NULL;
}

QStringList WbSolid::splitUniqueNamesByEscapedPattern(const QString &text, const QString &pattern) {
  QStringList result;
  // To check that the pattern matched and the first character is not escaped, given that
  // the name can end with '\' (i.e. '\\' because was escaped when writing), we have to
  // check that ':' is preceeded by zero or an even number of '\\'
  QRegularExpression re("[^\\\\](\\\\\\\\)*" + pattern);
  QRegularExpressionMatch match = re.match(text);
  int startIndex = 0;
  while (match.hasMatch()) {
    int capturedStart = match.capturedStart() + match.capturedLength() - pattern.size();
    result << text.mid(startIndex, capturedStart - startIndex);
    startIndex = match.capturedEnd();
    match = re.match(text, startIndex);
  }
  result << text.mid(startIndex, text.size() - startIndex);
  return result;
}

/////////////////////////
// Create WREN Objects //
/////////////////////////

void WbSolid::createWrenObjects() {
  // Center of mass representation
  const float centerOfMassMeshVertices[18] = {-0.5f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,  0.0f, -0.5f, 0.0f,
                                              0.0f,  1.0f, 0.0f, 0.0f, 0.0f, -0.5f, 0.0f, 0.0f,  1.0f};
  const float colors[18] = {1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
                            0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f};
  mCenterOfMassMesh = wr_static_mesh_line_set_new(6, centerOfMassMeshVertices, colors);
  mCenterOfMassMaterial = wr_phong_material_new();
  wr_phong_material_set_color_per_vertex(mCenterOfMassMaterial, true);
  wr_phong_material_set_transparency(mCenterOfMassMaterial, 0.5f);
  wr_material_set_default_program(mCenterOfMassMaterial, WbWrenShaders::lineSetShader());

  mCenterOfMassRenderable = wr_renderable_new();
  wr_renderable_set_cast_shadows(mCenterOfMassRenderable, false);
  wr_renderable_set_receive_shadows(mCenterOfMassRenderable, false);
  wr_renderable_set_material(mCenterOfMassRenderable, mCenterOfMassMaterial, NULL);
  wr_renderable_set_mesh(mCenterOfMassRenderable, WR_MESH(mCenterOfMassMesh));
  wr_renderable_set_visibility_flags(mCenterOfMassRenderable, WbWrenRenderingContext::VF_INVISIBLE_FROM_CAMERA);
  wr_renderable_set_drawing_mode(mCenterOfMassRenderable, WR_RENDERABLE_DRAWING_MODE_LINES);
  wr_renderable_set_drawing_order(mCenterOfMassRenderable, WR_RENDERABLE_DRAWING_ORDER_AFTER_1);

  mCenterOfMassTransform = wr_transform_new();
  wr_node_set_visible(WR_NODE(mCenterOfMassTransform), false);
  wr_transform_attach_child(mCenterOfMassTransform, WR_NODE(mCenterOfMassRenderable));

  // Global center of mass representation
  const float globalCenterOfMassVertices[18] = {
    -1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f, 1.0f,
  };

  mGlobalCenterOfMassMesh = wr_static_mesh_line_set_new(6, globalCenterOfMassVertices, NULL);

  mGlobalCenterOfMassMaterial = wr_phong_material_new();
  const float color[3] = {0.05f, 0.05f, 0.5f};
  wr_phong_material_set_color(mGlobalCenterOfMassMaterial, color);
  wr_phong_material_set_transparency(mGlobalCenterOfMassMaterial, 0.7f);
  wr_material_set_default_program(mGlobalCenterOfMassMaterial, WbWrenShaders::lineSetShader());

  mGlobalCenterOfMassRenderable = wr_renderable_new();
  wr_renderable_set_cast_shadows(mGlobalCenterOfMassRenderable, false);
  wr_renderable_set_receive_shadows(mGlobalCenterOfMassRenderable, false);
  wr_renderable_set_material(mGlobalCenterOfMassRenderable, mGlobalCenterOfMassMaterial, NULL);
  wr_renderable_set_mesh(mGlobalCenterOfMassRenderable, WR_MESH(mGlobalCenterOfMassMesh));
  wr_renderable_set_visibility_flags(mGlobalCenterOfMassRenderable, WbWrenRenderingContext::VF_INVISIBLE_FROM_CAMERA);
  wr_renderable_set_drawing_mode(mGlobalCenterOfMassRenderable, WR_RENDERABLE_DRAWING_MODE_LINES);
  wr_renderable_set_drawing_order(mGlobalCenterOfMassRenderable, WR_RENDERABLE_DRAWING_ORDER_AFTER_1);

  mGlobalCenterOfMassTransform = wr_transform_new();
  wr_node_set_visible(WR_NODE(mGlobalCenterOfMassTransform), false);
  wr_transform_attach_child(mGlobalCenterOfMassTransform, WR_NODE(mGlobalCenterOfMassRenderable));

  WbMatter::createWrenObjects();

  wr_transform_attach_child(wrenNode(), WR_NODE(mCenterOfMassTransform));

  // Global center of mass is attached to root node as it is already in absolute coordinates and also it is easier to handle.
  wr_transform_attach_child(wr_scene_get_root(wr_scene_get_instance()), WR_NODE(mGlobalCenterOfMassTransform));

  // Center of buoyancy
  mCenterOfBuoyancyMaterial = wr_phong_material_new();
  const float centerOfBuoyancyColor[3] = {0.5f, 0.5f, 0.8f};
  wr_phong_material_set_color(mCenterOfBuoyancyMaterial, centerOfBuoyancyColor);
  wr_phong_material_set_transparency(mCenterOfBuoyancyMaterial, 0.7f);
  wr_material_set_default_program(mCenterOfBuoyancyMaterial, WbWrenShaders::lineSetShader());
  mCenterOfBuoyancyRenderable = wr_renderable_new();
  wr_renderable_set_cast_shadows(mCenterOfBuoyancyRenderable, false);
  wr_renderable_set_receive_shadows(mCenterOfBuoyancyRenderable, false);
  wr_renderable_set_mesh(mCenterOfBuoyancyRenderable, WR_MESH(mGlobalCenterOfMassMesh));
  wr_renderable_set_material(mCenterOfBuoyancyRenderable, mCenterOfBuoyancyMaterial, NULL);
  wr_renderable_set_drawing_order(mCenterOfBuoyancyRenderable, WR_RENDERABLE_DRAWING_ORDER_AFTER_1);
  wr_renderable_set_drawing_mode(mCenterOfBuoyancyRenderable, WR_RENDERABLE_DRAWING_MODE_LINES);
  wr_renderable_set_visibility_flags(mCenterOfBuoyancyRenderable, WbWrenRenderingContext::VF_INVISIBLE_FROM_CAMERA);
  mCenterOfBuoyancyTransform = wr_transform_new();
  wr_node_set_visible(WR_NODE(mCenterOfBuoyancyTransform), false);
  wr_transform_attach_child(mCenterOfBuoyancyTransform, WR_NODE(mCenterOfBuoyancyRenderable));
  wr_transform_attach_child(wr_scene_get_root(wr_scene_get_instance()), WR_NODE(mCenterOfBuoyancyTransform));

  // Connects signals for further updates
  connect(WbWrenRenderingContext::instance(), &WbWrenRenderingContext::lineScaleChanged, this, &WbSolid::updateLineScale);

  updateLineScale();
  applyChangesToWren();
}

////////////////////////////
//   Create ODE Objects   //
////////////////////////////

void WbSolid::setSolidMerger() {
  if (mIsKinematic) {
    mSolidMerger = NULL;
    return;
  }

  const WbSolid *const us = jointParent() ? NULL : upperSolid();
  const bool inherit = us && us->physics() && name().compare("right wheel", Qt::CaseInsensitive) != 0 &&
                       name().compare("left wheel", Qt::CaseInsensitive) != 0;
  mSolidMerger = inherit ? us->solidMerger() : QPointer<WbSolidMerger>(new WbSolidMerger(this));
}

void WbSolid::setJointParents() {
  // TouchSensor special joint or fixed joint to static environment
  setOdeJointToUpperSolid();

  // new joints
  typedef QList<WbBasicJoint *>::const_iterator LCI;
  LCI end = mJointParents.constEnd();
  for (LCI it = mJointParents.constBegin(); it != end; ++it)
    (*it)->setJoint();
}

void WbSolid::setupSolidMerger() {
  // Detaches the solid if it was previously merged
  if (isSolidMerger()) {
    setJointParents();
    return;
  }

  if (mSolidMerger)
    mSolidMerger->removeSolid(this);

  // Sets the new solid merger
  setSolidMerger();

  dGeomID g = odeGeom();
  if (boundingObject() && g == NULL)
    createOdeGeoms();
  else if (g && mSolidMerger)
    mSolidMerger->addGeomToSpace(g);

  if (mSolidMerger) {
    assert(isDynamic());  // At this point mSolidMerger == NULL if mIsKinematic == false
    if (mOdeMass->mass == 0.0)
      createOdeMass();
    mSolidMerger->appendSolid(this);
    // Recursively assigns the WbSolid body to every non-space ODE dGeom
    g = odeGeom();
    if (g)
      mSolidMerger->attachGeomsToBody(g);
    if (mSolidMerger->isSet())
      mSolidMerger->mergeMass(this, false);
  }
}

// Recursive method that sets solid mergers, creates masses and attaches dGeoms from top to bottom
void WbSolid::setupSolidMergers() {
  setupSolidMerger();
  // Recurses through all first level solid descendants
  foreach (WbSolid *const solid, mSolidChildren)
    solid->setupSolidMergers();

  mMergerIsSet = true;
}

// Recursive method that sets children joints with referenced endpoints
void WbSolid::setJointChildrenWithReferencedEndpoint() {
  foreach (WbBasicJoint *const j, mJointChildren)
    if (j->solidReference()) {
      j->updateEndPoint();
      j->setJoint();
    }

  foreach (WbSolid *const solid, mSolidChildren)
    solid->setJointChildrenWithReferencedEndpoint();
}

void WbSolid::createOdeObjects() {
  if (boundingObject())
    boundingObject()->createOdeObjects();

  if (isTopLevel() || !mMergerIsSet) {  // the second condition is for newly inserted solids only
    setupSolidMergers();                // this recursion sets solid mergers but also creates dGeoms, dMasses
    setBodiesAndJointsToParents();      // this recursion sets bodies positions and joints to parents
    setJointChildrenWithReferencedEndpoint();
  }

  // Recurses through solid descendants
  WbPose::createOdeObjects();
}

// Sets recursively every ODE object which was not set during solid merger settings, i.e. bodies and joints to parents
void WbSolid::setBodiesAndJointsToParents() {
  assert(mMergerIsSet);
  if (isDynamic()) {
    if (isSolidMerger())
      mSolidMerger->setupOdeBody();
    const WbPhysics *const p = physics();
    connect(p, &WbPhysics::massOrDensityChanged, this, &WbSolid::updateOdeMass, Qt::UniqueConnection);
    connect(p, &WbPhysics::massOrDensityChanged, WbMassChecker::instance(), &WbMassChecker::checkMasses, Qt::UniqueConnection);
    connect(p, &WbPhysics::centerOfMassChanged, this, &WbSolid::updateOdeCenterOfMass, Qt::UniqueConnection);
    connect(p, &WbPhysics::inertialPropertiesChanged, this, &WbSolid::updateOdeInertiaMatrix, Qt::UniqueConnection);
    connect(p, &WbPhysics::dampingChanged, this, &WbSolid::updateOdeDamping, Qt::UniqueConnection);
  } else
    updateOdeGeomPosition();  // for kinematic solids

  // Recurses through solid descendants
  foreach (WbSolid *const solid, mSolidChildren)
    solid->setBodiesAndJointsToParents();

  WbBasicJoint *const pj = jointParent();
  if (pj)
    pj->updateAfterParentPhysicsChanged();  // needed also in kinematic mode

  if (isSolidMerger()) {
    // Sets joints
    setOdeJointToUpperSolid();

    // Sets 'new' joints
    if (pj)
      pj->setJoint();
  }
}

// Reset ODE joints (with no position offset) for every solid linked to this one
void WbSolid::resetJointsToLinkedSolids() {
  assert(mMergerIsSet);
  resetJointPositions(true);

  foreach (WbSolid *const solid, mSolidChildren)
    solid->resetJointPositions(true);

  foreach (WbBasicJoint *const j, mJointChildren)
    if (j->solidReference())
      j->resetJointPositions();
}

// Reset ODE joints (with no position offset) for every solid linked to this one or to one of its descendants
void WbSolid::resetJoints() {
  if (isSolidMerger())
    resetJointPositions(true);

  foreach (WbSolid *const solid, mSolidChildren)
    solid->resetJoints();
}

void WbSolid::createOdeGeoms() {
  assert(odeGeom() == NULL);
  dSpaceID space = mSolidMerger ? mSolidMerger->reservedSpace() : WbOdeContext::instance()->space();
  createOdeGeomFromBoundingObject(space);
}

void WbSolid::createOdeGeomFromInsertedGroupItem(WbBaseNode *node) {
  assert(node);

  dSpaceID space = upperSpace();
  assert(space);

  dGeomID insertedGeom = createOdeGeomFromNode(space, node);
  if (!insertedGeom)  // if the inserted node has no Geometry child or it has an indexed face set which is invalid
    return;

  if (isDynamic()) {
    assert(mSolidMerger);
    addMass(node);
    // Attaches the dGeom to merger's body and adjusts the mass of both solid and solid merger
    dGeomSetBody(insertedGeom, mSolidMerger->body());
    adjustOdeMass();
  } else
    updateOdeGeomPosition(insertedGeom);
}

// Methods modifying the mass
void WbSolid::updateTopSolidGlobalMass() const {
  WbSolid *const ts = topSolid();
  if (ts && ts->isPostFinalizedCalled()) {
    ts->updateGlobalCenterOfMass();
    ts->updateGlobalVolume();
  }
}

// Method correcting the ODE dMass of the WbSolid after insertion or deletion of a bounding WbGeometry; it is also called when
// the density and the mass field change
void WbSolid::adjustOdeMass(bool mergeMass) {
  if (mSolidMerger == NULL) {
    updateTopSolidGlobalMass();
    emit massPropertiesChanged();
    return;
  }

  const double currentMass = mReferenceMass->mass;

  updateCenterOfMass();

  if (currentMass <= MASS_ZERO_THRESHOLD) {
    dMassSetZero(mReferenceMass);  // clears possible roundoff errors (float addition/subtraction are not associative)
    if (mergeMass && physics()->mode() == WbPhysics::BOUNDING_OBJECT_BASED) {
      // makes sure ODE is fed with a (non-zero) suitable mass
      // deactivate warning when the mass is temporarily zeroed during a dictionary update
      setDefaultMassSettings(true, !WbNode::cUpdatingDictionary);
      mSolidMerger->mergeMass(this);

      // set mass displayed in the Solid's mass tab
      dMassSetParameters(mMassAroundCoM, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0);
      mMassAroundCoM->c[0] = mCenterOfMass.x();
      mMassAroundCoM->c[1] = mCenterOfMass.y();
      mMassAroundCoM->c[2] = mCenterOfMass.z();
      updateTopSolidGlobalMass();
      emit massPropertiesChanged();
    }
    return;
  }

  if (mUseInertiaMatrix) {  // true when the two inertia 3D-fields are filled and the CoM is also specified
    setOdeInertiaMatrix();
  } else {
    memcpy(mOdeMass, mReferenceMass, sizeof(dMass));
    const WbPhysics *const p = physics();
    const double fieldMass = p->mass();

    if (fieldMass > 0.0)
      dMassAdjust(mOdeMass, fieldMass);
    else {
      const double fieldDensity = p->density();
      if (fieldDensity >= 0.0)
        dMassAdjust(mOdeMass, (currentMass * fieldDensity) / REFERENCE_DENSITY);
    }

    memcpy(mMassAroundCoM, mOdeMass, sizeof(dMass));

    // Translate the mass to solid's origin
    if (p->centerOfMass().size() == 1) {
      dVector3 t;
      dSubtractVectors3(t, centerOfMass().ptr(), mReferenceMass->c);
      dMassTranslate(mOdeMass, t[0], t[1], t[2]);
    }
  }

  // merge mass and reset body, geoms and joints starting from and pointing to this solid
  if (mergeMass)
    mSolidMerger->mergeMass(this);

  // Adjust the global center of mass
  updateTopSolidGlobalMass();
  updateGraphicalGlobalCenterOfMass();
  emit massPropertiesChanged();
}

void WbSolid::addMassFromInsertedNode(WbBaseNode *node) {  // node is a WbGeometry or a WbPose
  assert(isDynamic() && mSolidMerger);
  addMass(node);
  adjustOdeMass();
}

void WbSolid::subtractOdeMass(const dMass *mass, bool adjustSolidMass) {
  if (mIsKinematic)
    return;

  // Modifies the Solid reference mass (based on boundingObject)
  double m1000 = mReferenceMass->mass;
  double m = mass->mass;
  const double massDifference = m1000 - m;
  if (massDifference <= MASS_ZERO_THRESHOLD)
    dMassSetZero(mReferenceMass);
  else {
    const double r = 1.0 / massDifference;
    m *= r;
    m1000 *= r;
    dAddScaledVectors3(mReferenceMass->c, mReferenceMass->c, mass->c, m1000, -m);
    WbSolidUtilities::subtractInertiaMatrix(mReferenceMass->I, mass->I);
    mReferenceMass->mass = massDifference;
  }

  // Modifies the Solid mass in use
  if (adjustSolidMass) {
    adjustOdeMass();
    awake();
  }
}

void WbSolid::correctOdeMass(const dMass *mass, WbBaseNode *node, bool adjustSolidMass) {
  if (mIsKinematic)
    return;

  subtractOdeMass(mass, false);
  addMass(node);

  if (adjustSolidMass) {  // default case
    adjustOdeMass();
    awake();
  }
}

void WbSolid::removeBoundingGeometry() {
  if (isBeingDeleted())
    return;

  const WbGeometry *const geometry = dynamic_cast<WbGeometry *>(sender());
  const dMass *const dmass = geometry->odeMass();

  if (isDynamic() && dmass->mass > 0.0) {
    // modify the mass only if it is computed by means of the boundingObject
    subtractOdeMass(dmass, physics()->mode() == WbPhysics::BOUNDING_OBJECT_BASED);
  }
}

// This is the default joint creation behavior
// this method is overridden in the WbTouchSensor class
dJointID WbSolid::createJoint(dBodyID body, dBodyID parentBody, dWorldID world) const {
  dJointID odeJoint = dJointCreateFixed(world, 0);

  setJoint(odeJoint, body, parentBody);

  return odeJoint;
}

void WbSolid::setJoint(dJointID joint, dBodyID body, dBodyID parentBody) const {
  dJointAttach(joint, parentBody, body);
  dJointSetFixed(joint);
}

void WbSolid::printKinematicWarningIfNeeded() {
  if (mKinematicWarningPrinted || !mHasDynamicSolidDescendant || !belongsToStaticBasis())
    return;

  mKinematicWarningPrinted = true;
  parsingWarn(tr("This node is controlled in kinematics mode "
                 "but some Solid descendant nodes have physics and won't move along with this node."));
}

WbVector3 WbSolid::relativeLinearVelocity(const WbSolid *parentSolid) const {
  WbVector3 l = isDynamic() ? solidMerger()->solid()->linearVelocity() : linearVelocity();

  const WbSolid *solid = this;
  // if this solid is kinematic we need to add the velocities of the parents
  if (solid->isKinematic()) {
    while (!solid->isTopSolid() && solid != parentSolid) {
      solid = solid->upperSolid();
      l = solid->rotationMatrix() * l;
      l += solid->linearVelocity();
      if (!solid->isKinematic())
        break;
    }
  } else if (parentSolid != NULL) {  // in case of dynamic solid, the velocity is already absolute
    while (!solid->isTopSolid() && solid != parentSolid)
      solid = solid->upperSolid();
    l -= solid->isDynamic() ? solid->solidMerger()->solid()->linearVelocity() : solid->linearVelocity();
  }

  assert(solid == parentSolid || parentSolid == NULL);
  return l;
}

WbVector3 WbSolid::relativeAngularVelocity(const WbSolid *parentSolid) const {
  WbVector3 a = isDynamic() ? solidMerger()->solid()->angularVelocity() : angularVelocity();

  const WbSolid *solid = this;
  // if this solid is kinematic we need to add the velocities of the parents
  if (solid->isKinematic()) {
    while (!solid->isTopSolid() && solid != parentSolid) {
      solid = solid->upperSolid();
      a = solid->rotationMatrix() * a;
      a += solid->angularVelocity();
      if (!solid->isKinematic())
        break;
    }
  } else if (parentSolid != NULL) {  // in case of dynamic solid, the velocity is already absolute
    while (!solid->isTopSolid() && solid != parentSolid)
      solid = solid->upperSolid();
    a -= solid->isDynamic() ? solid->solidMerger()->solid()->angularVelocity() : solid->angularVelocity();
  }

  assert(solid == parentSolid || parentSolid == NULL);
  return a;
}

void WbSolid::setLinearVelocity(const double velocity[3]) {
  mLinearVelocity->setValue(velocity[0], velocity[1], velocity[2]);
  if (isSolidMerger()) {
    dBodyID b = body();
    dBodySetLinearVel(b, velocity[0], velocity[1], velocity[2]);
  }
  printKinematicWarningIfNeeded();
}

void WbSolid::setAngularVelocity(const double velocity[3]) {
  mAngularVelocity->setValue(velocity[0], velocity[1], velocity[2]);
  if (isSolidMerger()) {
    dBodyID b = body();
    dBodySetAngularVel(b, velocity[0], velocity[1], velocity[2]);
  }
  printKinematicWarningIfNeeded();
}

void WbSolid::updateIsLinearVelocityNull() {
  mIsLinearVelocityNull = mLinearVelocity->value().isNull();
}

void WbSolid::updateIsAngularVelocityNull() {
  mIsAngularVelocityNull = mAngularVelocity->value().isNull();
}

dBodyID WbSolid::bodyMerger() const {
  assert(mIsKinematic || mSolidMerger);
  return isDynamic() ? mSolidMerger->body() : NULL;
}

dBodyID WbSolid::body() const {
  return isSolidMerger() ? mSolidMerger->body() : NULL;
}

void WbSolid::appendJointParent(WbBasicJoint *joint) {
  mJointParents.append(joint);
}

void WbSolid::removeJointParent(WbBasicJoint *joint) {
  mJointParents.removeOne(joint);
}

bool WbSolid::needJointToUpperSolid(const WbSolid *upperSolid) const {
  // create a fixed joint to the static environment only if
  // this node doesn't have any joint ancestor and any dynamic solid ancestor
  return mJointParents.isEmpty() && upperSolid->belongsToStaticBasis();
}

void WbSolid::setOdeJointToUpperSolid() {
  const WbSolid *const us = jointParent() ? NULL : upperSolid();
  const bool b = us && needJointToUpperSolid(us) && isSolidMerger() && (us->isDynamic() || us->belongsToStaticBasis());
  if (mJoint == NULL && b) {
    mJoint = createJoint(body(), us->bodyMerger(), WbOdeContext::instance()->world());
    return;
  }

  if (mJoint == NULL)
    return;

  if (b)
    // if the upper solid has no body, the solid is fixed to the static environment
    setJoint(mJoint, body(), us->bodyMerger());
  else
    // Removes the joint from simulation without destroying it
    setJoint(mJoint, NULL, NULL);
}

void WbSolid::setGeomMatter(dGeomID g, WbBaseNode *node) {
  if (mSolidMerger) {
    dGeomSetBody(g, mSolidMerger->body());
    addMassFromInsertedNode(node);
  }
}
/////////////////////
// Update Methods  //
/////////////////////

// Resets recursively ODE dGeoms positions, dBodies and joints starting from *this
void WbSolid::handleJerk() {
  jerk(false);
  if (!belongsToStaticBasis())
    awake();
  else
    WbWorld::instance()->awake();
}

void WbSolid::updateTranslation() {
  WbMatter::updateTranslation();

  if ((mGlobalCenterOfMassRepresentationIsEnabled || mSupportPolygonRepresentation) &&
      WbSimulationState::instance()->isPaused()) {
    float position[3];
    computedGlobalCenterOfMass().toFloatArray(position);
    wr_transform_set_position(mGlobalCenterOfMassTransform, position);
  }

  if (!mJointParents.isEmpty() && WbSimulationState::instance()->isPaused())
    emit positionChangedArtificially();
}

void WbSolid::updateRotation() {
  WbMatter::updateRotation();

  if ((mGlobalCenterOfMassRepresentationIsEnabled || mSupportPolygonRepresentation) &&
      WbSimulationState::instance()->isPaused()) {
    float position[3];
    computedGlobalCenterOfMass().toFloatArray(position);
    wr_transform_set_position(mGlobalCenterOfMassTransform, position);
  }

  if (!mJointParents.isEmpty() && WbSimulationState::instance()->isPaused())
    emit positionChangedArtificially();
}

// Creates and updates, or destroys, the ODE dBody according to the existence of a WbPhysics node
void WbSolid::updatePhysics() {
  assert(areOdeObjectsCreated());

  if (isBeingDeleted())
    return;

  // this handles the deleted physics cases, we disable the optional renderings
  // that depend on the solid having a physics node.
  if (!mPhysics->value()) {
    if (isTopSolid())
      showSupportPolygonRepresentation(false);

    showGlobalCenterOfMassRepresentation(false);
    showCenterOfBuoyancyRepresentation(false);
  }

  bool previousKinematic = mIsKinematic;
  mIsKinematic = mPhysics->value() == NULL || mIsPermanentlyKinematic;
  if (mUseInertiaMatrix && mPhysics->value() != NULL)
    mUseInertiaMatrix = false;

  if (mSolidMerger == NULL || mSolidMerger->solid() == this) {
    mMergerIsSet = false;
    delete mSolidMerger.data();
  }

  if (mOdeMass && mPhysics->value())
    dMassSetZero(mOdeMass);  // force recomputing the ODE mass
  setupSolidMergers();
  setBodiesAndJointsToParents();
  setJointChildrenWithReferencedEndpoint();

  adjustOdeMass();
  applyMassCenterToWren();
  refreshPhysicsRepresentation();

  if (previousKinematic != mIsKinematic)
    updateDynamicSolidDescendantFlag();
}

void WbSolid::updateRadarCrossSection() {
  if (mRadarCrossSection->value() > 0.0) {
    if (!WbWorld::instance()->radarTargetSolids().contains(this))
      WbWorld::instance()->addRadarTarget(this);
  } else if (WbWorld::instance()->radarTargetSolids().contains(this))
    WbWorld::instance()->removeRadarTarget(this);
}

void WbSolid::updateRecognitionColors() {
  WbRgb segmentationColor(0.0, 0.0, 0.0);
  if (!mRecognitionColors->isEmpty()) {
    if (!WbWorld::instance()->cameraRecognitionObjects().contains(this))
      WbWorld::instance()->addCameraRecognitionObject(this);
    segmentationColor = mRecognitionColors->item(0);
  } else if (WbWorld::instance()->cameraRecognitionObjects().contains(this))
    WbWorld::instance()->removeCameraRecognitionObject(this);

  // set segmentation color in child nodes
  WbGroup::updateSegmentationColor(segmentationColor);
}

void WbSolid::updateSegmentationColor(const WbRgb &color) {
  // apply segmentation color from parent node if needed
  if (!mRecognitionColors->isEmpty())
    // this node already defines different recognitionColors
    return;

  WbGroup::updateSegmentationColor(color);
}

void WbSolid::updateOdeMass() {
  assert(isDynamic());

  const WbPhysics *const p = physics();
  if (!p->hasApositiveMassOrDensity())
    return;

  p->checkMassAndDensity();

  if (mUseInertiaMatrix && p->mode() != WbPhysics::CUSTOM_INERTIA_MATRIX)
    applyToOdeMass();  // the inertia computation mode has changed
  else
    adjustOdeMass();

  awake();
  refreshPhysicsRepresentation();
}

void WbSolid::setOdeInertiaMatrix() {
  assert(isDynamic() && physics()->mode() == WbPhysics::CUSTOM_INERTIA_MATRIX);
  const WbPhysics *const p = physics();
  mUseInertiaMatrix = true;
  const WbMFVector3 &inertia = p->inertiaMatrix();
  const WbVector3 &v0 = inertia.item(0);
  const WbVector3 &v1 = inertia.item(1);
  dMassSetParameters(mOdeMass, p->mass(), 0.0, 0.0, 0.0, v0.x(), v0.y(), v0.z(), v1.x(), v1.y(), v1.z());

  memcpy(mMassAroundCoM, mOdeMass, sizeof(dMass));
  updateCenterOfMass();
  const WbVector3 &com = centerOfMass();
  dMassTranslate(mOdeMass, com.x(), com.y(), com.z());  // translates inertia matrix to solid frame's origin
  emit massPropertiesChanged();
}

void WbSolid::updateOdeInertiaMatrix() {
  assert(isDynamic() && physics()->mode() == WbPhysics::CUSTOM_INERTIA_MATRIX);

  setOdeInertiaMatrix();
  mSolidMerger->mergeMass(this);
  awake();

  refreshPhysicsRepresentation();
}

void WbSolid::setInertiaMatrixFromBoundingObject() {
  assert(isDynamic() && hasAvalidBoundingObject() && physics()->hasApositiveMassOrDensity());

  // Uses the density or the mass of the Physics node together with the geometries
  // in the boundingObject to compute the inertia matrix of the solid.

  dMass dmass;
  dMassSetZero(&dmass);

  // Adds the masses of all the primitives lying in the bounding object
  WbSolidUtilities::addMass(&dmass, boundingObject(), REFERENCE_DENSITY);
  memcpy(mReferenceMass, &dmass, sizeof(dMass));

  // Computes the inertia matrix around the center of mass of the bounding object
  const dReal *const com = mReferenceMass->c;
  dMassTranslate(&dmass, -com[0], -com[1], -com[2]);

  const WbField *const parameter = findField("physics", true)->parameter();
  WbPhysics *const p = parameter ? static_cast<WbPhysics *>(static_cast<WbSFNode *>(parameter->value())->value()) : physics();

  // Sets the actual total mass to mReferenceMass
  double boundingObjectMass = mReferenceMass->mass;
  if (p->mass() > 0.0)
    boundingObjectMass = p->mass();
  else {
    boundingObjectMass *= p->density() / REFERENCE_DENSITY;
    p->setMass(boundingObjectMass, true);
    p->parsingInfo(tr("'mass' set as bounding object's mass based on 'density'."));
  }

  // Adjust the total according to mass and density fields
  dMassAdjust(mReferenceMass, boundingObjectMass);

  p->setDensity(-1.0, true);

  const double *const I = mReferenceMass->I;
  p->setInertiaMatrix(I[0], I[5], I[10], I[1], I[2], I[6], true);
  p->checkInertiaMatrix(false);

  const double *const c = mReferenceMass->c;
  p->setCenterOfMass(c[0], c[1], c[2], true);
  p->parsingInfo(tr("Bounding object's center of mass inserted."));

  p->updateMode();
  if (parameter)
    physics()->updateMode();

  updateOdeInertiaMatrix();
}

void WbSolid::updateOdeCenterOfMass() {
  assert(isDynamic() && mSolidMerger);
  updateCenterOfMass();

  applyToOdeMass();
  mSolidMerger->setGeomAndBodyPositions(true);  // reset also joints passing through this solid
  awake();

  refreshPhysicsRepresentation();
}

void WbSolid::updateOdeDamping() {
  assert(isDynamic() && mSolidMerger);
  mSolidMerger->setOdeDamping();
  awake();
}

void WbSolid::updateBoundingObject() {
  if (mBoundingObject->value() != NULL) {
    WbBaseNode *node = dynamic_cast<WbBaseNode *>(mBoundingObject->value());
    assert(node);
    if (!isBoundingObjectFinalizationCompleted(node))
      // postpone bounding object update after finalization
      return;

    createOdeGeoms();
    updateOdeGeomPosition();
    dGeomID g = odeGeom();
    if (g && mSolidMerger) {
      mSolidMerger->attachGeomsToBody(g);
      createOdeMass(false);
      mSolidMerger->mergeMass(this);
    }
  }

  mBoundingObjectHasChanged = true;
  refreshPhysicsRepresentation();
}

// Updates of children nodes

void WbSolid::collectSolidChildren(const WbGroup *group, bool connectSignals, QVector<WbSolid *> &solidChildren,
                                   QVector<WbBasicJoint *> &jointChildren, QVector<WbPropeller *> &propellerChildren) {
  const WbMFNode *const ch = group->childrenField();
  if (connectSignals) {
    connect(ch, &WbMFNode::changed, this, &WbSolid::updateChildren, Qt::UniqueConnection);
    connect(group, &WbGroup::finalizedChildAdded, this, &WbSolid::refreshPhysicsRepresentation, Qt::UniqueConnection);
    connect(group, &WbGroup::finalizedChildAdded, this, &WbSolid::updateTopSolidGlobalMass, Qt::UniqueConnection);
  }
  WbMFNode::Iterator it(ch);
  while (it.hasNext()) {
    WbNode *const n = it.next();

    // cppcheck-suppress constVariablePointer
    WbSolid *const solid = dynamic_cast<WbSolid *>(n);
    if (solid) {
      solidChildren.append(solid);
      continue;
    }

    // cppcheck-suppress constVariablePointer
    WbBasicJoint *j = dynamic_cast<WbBasicJoint *>(n);
    if (j) {
      jointChildren.append(j);
      // cppcheck-suppress constVariablePointer
      WbSolid *const ep = j->solidEndPoint();
      if (ep && j->solidReference() == NULL) {
        solidChildren.append(ep);
        continue;
      }
    }

    // cppcheck-suppress constVariablePointer
    WbPropeller *propeller = dynamic_cast<WbPropeller *>(n);
    if (propeller) {
      propellerChildren.append(propeller);
      continue;
    }

    const WbGroup *const groupChild = dynamic_cast<WbGroup *>(n);
    if (groupChild) {
      collectSolidChildren(groupChild, connectSignals, solidChildren, jointChildren, propellerChildren);
      continue;
    }

    const WbSlot *slot = dynamic_cast<WbSlot *>(n);
    if (slot) {
      if (slot->hasEndPoint()) {
        WbSlot *sep = slot->slotEndPoint();
        while (sep) {
          slot = sep;
          sep = slot->slotEndPoint();
        }
        if (slot->solidEndPoint())
          solidChildren.append(slot->solidEndPoint());
        else if (slot->groupEndPoint())
          collectSolidChildren(slot->groupEndPoint(), connectSignals, solidChildren, jointChildren, propellerChildren);
        else {
          j = dynamic_cast<WbBasicJoint *>(slot->endPoint());
          if (j) {
            jointChildren.append(j);
            // cppcheck-suppress constVariablePointer
            WbSolid *const ep = j->solidEndPoint();
            if (ep && j->solidReference() == NULL) {
              solidChildren.append(ep);
              continue;
            }
          }

          propeller = dynamic_cast<WbPropeller *>(slot->endPoint());
          if (propeller) {
            propellerChildren.append(propeller);
            continue;
          }
        }
      }
    }
  }

  if (isPostFinalizedCalled())
    updateDynamicSolidDescendantFlag();
}

void WbSolid::updateDynamicSolidDescendantFlag() {
  mHasDynamicSolidDescendant = false;
  foreach (const WbSolid *s, mSolidChildren) {
    if (!s->isPostFinalizedCalled())
      // postpone flag update after finalization
      return;

    if (s->isDynamic() || s->mHasDynamicSolidDescendant) {
      mHasDynamicSolidDescendant = true;
      break;
    }
  }

  WbSolid *us = upperSolid();
  if (us && us->isPostFinalizedCalled())
    us->updateDynamicSolidDescendantFlag();
}

void WbSolid::updateChildrenAfterJointEndPointChange(WbBaseNode *node) {
  if (node)
    updateChildren();
}

void WbSolid::updateChildren() {
  mSolidChildren.clear();
  mJointChildren.clear();
  mPropellerChildren.clear();
  collectSolidChildren(this, true, mSolidChildren, mJointChildren, mPropellerChildren);

  foreach (WbSolid *const solid, mSolidChildren) {
    connect(solid, &WbSolid::destroyed, this, &WbSolid::updateChildren, Qt::UniqueConnection);
    connect(solid, &WbSolid::destroyed, this, &WbSolid::refreshPhysicsRepresentation, Qt::UniqueConnection);
    connect(solid, &WbSolid::physicsPropertiesChanged, this, &WbSolid::refreshPhysicsRepresentation, Qt::UniqueConnection);
  }
  foreach (WbBasicJoint *const jointChild, mJointChildren)
    connect(jointChild, &WbBasicJoint::endPointChanged, this, &WbSolid::updateChildrenAfterJointEndPointChange,
            Qt::UniqueConnection);
}

bool WbSolid::resetJointPositions(bool allParents) {
  bool b = false;

  setOdeJointToUpperSolid();

  foreach (WbBasicJoint *const j, mJointParents) {
    if (allParents || j->upperSolid()->belongsToStaticBasis())
      b |= j->resetJointPositions();
  }

  return b;
}

void WbSolid::updateGlobalCenterOfMass() {
  mGlobalCenterOfMass.setXyz(0.0, 0.0, 0.0);
  mGlobalMass = 0.0;
  foreach (WbSolid *const solid, mSolidChildren) {
    if (!solid->isPreFinalizedCalled())
      // skip until finalization is completed
      // it could happen in particular in case of multiple instances of PROTO parameter node
      return;

    solid->updateGlobalCenterOfMass();
    const double childGlobalMass = solid->globalMass();
    mGlobalMass += childGlobalMass;
    mGlobalCenterOfMass += childGlobalMass * solid->globalCenterOfMass();
  }

  if (isDynamic()) {
    mGlobalCenterOfMass += mOdeMass->mass * (matrix() * centerOfMass());
    mGlobalMass += mOdeMass->mass;
  }

  if (mGlobalMass > 0.0)
    mGlobalCenterOfMass /= mGlobalMass;
  else
    mGlobalCenterOfMass = position();
}

void WbSolid::updateCenterOfBuoyancy() {
  assert(isDynamic());

  const int size = mListOfImmersions.size();
  double immersedMass = 0.0;
  mCenterOfBuoyancy.setXyz(0.0, 0.0, 0.0);
  for (int i = 0; i < size; ++i) {
    const dImmersionGeom &ig = mListOfImmersions.at(i);
    const double immersedVolume = ig.volume;
    const double *const cob = ig.buoyancyCenter;
    const dReal fluidDensity = dFluidGetDensity(dGeomGetFluid(ig.g2));
    const dReal fluidMass = fluidDensity * immersedVolume;
    mCenterOfBuoyancy += fluidMass * WbVector3(cob[0], cob[1], cob[2]);
    immersedMass += fluidMass;
  }

  if (immersedMass > 0.0)
    mCenterOfBuoyancy /= immersedMass;
}

double WbSolid::averageDensity() const {
  return mGlobalVolume > 0.0 ? mGlobalMass / mGlobalVolume : -1.0;
}

void WbSolid::updateGlobalVolume() {
  double cumulativeVolume = 0.0;

  foreach (WbSolid *const solid, mSolidChildren) {
    if (!solid->isPreFinalizedCalled())
      // skip until finalization is completed
      // it could happen in particular in case of multiple instances of PROTO parameter node
      return;
    solid->updateGlobalVolume();
    cumulativeVolume += solid->globalVolume();
  }

  mGlobalVolume = cumulativeVolume + 0.001 * mReferenceMass->mass;
}

void WbSolid::updateCenterOfMass() {
  assert(isDynamic());

  WbPhysics *const p = physics();
  p->updateMode();
  const int mode = p->mode();

  mCenterOfMass.setXyz(0.0, 0.0, 0.0);

  switch (mode) {
    case WbPhysics::CUSTOM_INERTIA_MATRIX:
      mCenterOfMass = p->centerOfMass().item(0);
      break;
    case WbPhysics::BOUNDING_OBJECT_BASED: {
      if (p->centerOfMass().size() == 1) {
        mCenterOfMass = p->centerOfMass().item(0);
      } else if (mBoundingObject->value() != NULL)
        mCenterOfMass.setXyz(mReferenceMass->c[0], mReferenceMass->c[1], mReferenceMass->c[2]);
      break;
    }
    default:
      assert(mode == WbPhysics::INVALID);
  }

  applyMassCenterToWren();
}

////////////////////
// Apply Methods  //
////////////////////

// Apply to WREN

void WbSolid::applyMassCenterToWren() {
  if (!areWrenObjectsInitialized())
    return;

  if (mIsKinematic) {
    wr_node_set_visible(WR_NODE(mCenterOfMassTransform), false);
    return;
  }

  // if the CoM is (0, 0, 0), it coincides with the axes center, so we hide it in this case
  const bool massCenterVisible = isSelected() && !mCenterOfMass.isNull();
  if (massCenterVisible) {
    float position[3];
    mCenterOfMass.toFloatArray(position);

    wr_transform_set_position(mCenterOfMassTransform, position);
    wr_node_set_visible(WR_NODE(mCenterOfMassTransform), true);
  } else
    wr_node_set_visible(WR_NODE(mCenterOfMassTransform), false);
}

void WbSolid::updateLineScale() {
  WbMatter::updateLineScale();

  const float lineScale = wr_config_get_line_scale() * WbWrenRenderingContext::SOLID_LINE_SCALE_FACTOR;
  const float scale[3] = {lineScale, lineScale, lineScale};

  wr_transform_set_scale(mCenterOfBuoyancyTransform, scale);
  wr_transform_set_scale(mGlobalCenterOfMassTransform, scale);
  wr_transform_set_scale(mCenterOfMassTransform, scale);

  if (mSupportPolygonRepresentation)
    mSupportPolygonRepresentation->setScale(scale);
}

void WbSolid::applyChangesToWren() {
  WbMatter::applyChangesToWren();
  applyMassCenterToWren();
  refreshPhysicsRepresentation();
}

void WbSolid::applyVisibilityFlagsToWren(bool selected) {
  WbMatter::applyVisibilityFlagsToWren(selected);

  if (isDynamic() && !centerOfMass().isNull())
    wr_node_set_visible(WR_NODE(mCenterOfMassTransform), selected);
}

void WbSolid::setDefaultMassSettings(bool applyCenterOfMassTranslation, bool warning) {
  const double fieldMass = physics()->mass();
  if (fieldMass > 0.0) {
    dMassSetParameters(mOdeMass, fieldMass, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0);
    if (warning)
      parsingWarn(
        tr("Undefined inertia matrix: using the identity matrix. Please specify 'boundingObject' or 'inertiaMatrix' values."));
  } else {
    dMassSetParameters(mOdeMass, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0);
    if (warning) {
      if (physics()->density() > 0.0)
        parsingWarn(
          tr("Mass is invalid because 'boundingObject' is not defined. Using default mass properties: mass = 1, inertia "
             "matrix = identity"));
      else
        parsingWarn(
          tr("Mass is invalid: %1. Using default mass properties: mass = 1, inertia matrix = identity").arg(fieldMass));
    }
  }

  if (applyCenterOfMassTranslation)
    dMassTranslate(mOdeMass, mCenterOfMass.x(), mCenterOfMass.y(), mCenterOfMass.z());
}

// Compute the mass and the inertia around solid frame's origin
void WbSolid::createOdeMass(bool reset) {
  assert(isDynamic());

  if (reset) {
    dMassSetZero(mReferenceMass);
    dMassSetZero(mOdeMass);
  }

  // Adds the masses of all the primitives lying in the bounding object
  const WbPhysics *const p = physics();
  const bool customMass = p->mode() == WbPhysics::CUSTOM_INERTIA_MATRIX;
  // needed for average density and average damping
  WbSolidUtilities::addMass(mReferenceMass, boundingObject(), REFERENCE_DENSITY, !customMass);

  // Checks whether there is a valid inertia matrix, and uses it if so
  if (customMass)
    setOdeInertiaMatrix();
  else {
    mUseInertiaMatrix = false;
    // We rule out the case of a boundingObject with no Geometry inside
    if (mReferenceMass->mass <= 0.0)
      setDefaultMassSettings(false);
    else {
      // Uses the density or the mass of the Physics node together with the geometries
      // in the boundingObject to compute the inertia matrix of the solid.
      memcpy(mOdeMass, mReferenceMass, sizeof(dMass));
    }

    updateCenterOfMass();

    assert(mOdeMass->mass > 0.0);

    const double fieldDensity = p->density();
    const double fieldMass = p->mass();

    // Sets the actual total mass
    double actualMass;
    if (fieldMass > 0.0)
      actualMass = fieldMass;
    else if (fieldDensity != REFERENCE_DENSITY)
      actualMass = mOdeMass->mass * fieldDensity / REFERENCE_DENSITY;
    else
      actualMass = mOdeMass->mass;

    // Adjust the total according to mass and density fields
    dMassAdjust(mOdeMass, actualMass);

    memcpy(mMassAroundCoM, mOdeMass, sizeof(dMass));

    // Translate the mass to solid's origin
    if (p->centerOfMass().size() == 1) {
      dVector3 t;
      dSubtractVectors3(t, centerOfMass().ptr(), mReferenceMass->c);
      dMassTranslate(mOdeMass, t[0], t[1], t[2]);
    }

    updateTopSolidGlobalMass();
    emit massPropertiesChanged();
  }
}

double WbSolid::mass() const {
  return mOdeMass->mass;
}

double WbSolid::density() const {
  const double d = isDynamic() ? physics()->density() : -1.0;
  const double v = volume();
  return d >= 0.0 ? d : v > 0.0 ? mOdeMass->mass / v : -1.0;
}

double WbSolid::volume() const {
  return 0.001 * mReferenceMass->mass;
}

const double *WbSolid::inertiaMatrix() const {
  return mMassAroundCoM->I;
}

void WbSolid::applyToOdeMass() {
  assert(isDynamic() && mSolidMerger);
  const WbPhysics *const p = physics();
  if (!p->hasApositiveMassOrDensity())
    return;

  createOdeMass();
  mSolidMerger->mergeMass(this);
}

void WbSolid::updateTransformForPhysicsStep() {
  if (mUpdatedInStep)
    return;

  applyPhysicsTransform();

  QList<WbSolid *> reversedList;
  reversedList << this;
  WbSolid *s = NULL;
  WbNode *p = parentNode();
  while (p != NULL && !p->isWorldRoot()) {
    s = dynamic_cast<WbSolid *>(p);
    if (s != NULL) {
      if (s->mUpdatedInStep)
        break;  // ancestor nodes already updated
      reversedList.prepend(s);
    }
    p = p->parentNode();
  }

  // update transform from root to current node as applyPhysicsTransform uses the upper transform matrix
  QListIterator<WbSolid *> it(reversedList);
  while (it.hasNext()) {
    s = it.next();
    s->applyPhysicsTransform();
    s->mUpdatedInStep = true;
  }
}

void WbSolid::applyPhysicsTransform() {
  dVector3 result;  // VRML translation
  dQuaternion qr;   // VRML rotation

  // get current body rotation
  dBodyID b = body();
  if (!b)
    return;
  dBodyCopyQuaternion(b, qr);

  // update linear and angular velocity
  if (mLinearVelocity && mAngularVelocity) {
    const double *const l = dBodyGetLinearVel(b);
    const double *const a = dBodyGetAngularVel(b);
    mLinearVelocity->setValue(l[0], l[1], l[2]);
    mAngularVelocity->setValue(a[0], a[1], a[2]);
  }

  // find Solid merger's frame center in world coordinates
  const WbVector3 &com = mSolidMerger->centerOfMass();
  if (com.isNull())
    dBodyCopyPosition(b, result);
  else
    // Solid center != com in this case
    dBodyGetRelPointPos(b, -com.x(), -com.y(), -com.z(), result);
  assert(!std::isnan(result[0]));
  // printf("new body pos = %f, %f, %f (apply phy.)\n", result[0], result[1], result[2]);
  const WbPose *const up = upperPose();
  if (up) {
    const WbMatrix4 &upm = up->matrix();
    const WbVector3 &prel = upm.pseudoInversed(WbVector3(result));
    result[0] = prel[0];
    result[1] = prel[1];
    result[2] = prel[2];
    // printf("result = %f, %f, %f (apply phy.))\n", result[0], result[1], result[2]);
    // find rotation difference between upper pose and solid child
    const WbQuaternion &q = upm.extractedQuaternion();
    dQMultiply1(qr, q.ptr(), dBodyGetQuaternion(b));
  }

  const double norm = sqrt(qr[1] * qr[1] + qr[2] * qr[2] + qr[3] * qr[3]);
  if (std::isnan(qr[0]) || std::isnan(norm) || norm == 0.0) {
    setTransformFromOde(result[0], result[1], result[2], 0.0, 0.0, 1.0, 0.0);
    return;
  }

  double angle = 2.0 * atan2(norm, qr[0]);  // in the range [-2 * M_PI, 2 * M_PI]
  if (angle < -M_PI)
    angle += 2.0 * M_PI;
  else if (angle > M_PI)
    angle -= 2.0 * M_PI;

  const double normInv = 1.0 / norm;
  qr[1] *= normInv;
  qr[2] *= normInv;
  qr[3] *= normInv;

  // block signals from WbPose (baseclass): we don't want to update the bodies and the geoms
  // printf("pos = %f, %f, %f\n", result[0], result[1], result[2]);
  setTransformFromOde(result[0], result[1], result[2], qr[1], qr[2], qr[3], angle);
}

//////////////////
// Run Methods  //
//////////////////

void WbSolid::postPhysicsStep() {
  int i = 0;
  dBodyID odeBody = this->body();

  if (mResetPhysicsInStep) {
    // physics reset from Supervisor: if the solid is also moved from Supervisor in the same step, ODE may overwrite velocities
    // and forces based on the jerk
    resetSingleSolidPhysics();
    if (mSolidMerger)
      mSolidMerger->setBodyArtificiallyDisabled(false);
    mResetPhysicsInStep = false;
  }

  if (odeBody && dBodyIsEnabled(odeBody))
    applyPhysicsTransform();

  // Warning: do not use foreach here => Qt foreach loop are very inefficient here
  for (i = 0; i < mJointChildren.size(); ++i)
    if (mJointChildren.at(i)->isEnabled())
      mJointChildren.at(i)->postPhysicsStep();

  for (i = 0; i < mSolidChildren.size(); ++i)
    mSolidChildren.at(i)->postPhysicsStep();
}

void WbSolid::prePhysicsStep(double ms) {
  int i = 0;

  if (handleJerkIfNeeded())
    mMovedChildren.clear();
  else if (!mMovedChildren.isEmpty())
    childrenJerk();

  if (mIsKinematic && robot())
    updateOdeGeomPosition();

  // Update position in kinematic mode
  if (mIsKinematic && mLinearVelocity && !mIsLinearVelocityNull)
    translate(mLinearVelocity->value() * (ms / 1000));
  // Update orientation in kinematic mode
  if (mIsKinematic && mAngularVelocity && !mIsAngularVelocityNull)
    rotate(mAngularVelocity->value() * (ms / 1000));

  // Warning: do not use foreach here => Qt foreach loop are very inefficient here
  for (i = 0; i < mJointChildren.size(); ++i)
    if (mJointChildren.at(i)->solidEndPoint())
      mJointChildren.at(i)->prePhysicsStep(ms);

  for (i = 0; i < mSolidChildren.size(); ++i)
    mSolidChildren.at(i)->prePhysicsStep(ms);

  for (i = 0; i < mPropellerChildren.size(); ++i)
    mPropellerChildren.at(i)->prePhysicsStep(ms);

  mUpdatedInStep = false;
}

////////////
// Others //
////////////

// Accessors to relatives

WbBasicJoint *WbSolid::jointParent() const {
  const WbSlot *parentSlot = dynamic_cast<WbSlot *>(parentNode());
  if (parentSlot) {
    const WbSlot *granParentSlot = dynamic_cast<WbSlot *>(parentSlot->parentNode());
    if (granParentSlot)
      return dynamic_cast<WbBasicJoint *>(granParentSlot->parentNode());
  }
  return dynamic_cast<WbBasicJoint *>(parentNode());
}

dBodyID WbSolid::upperSolidBody() const {
  return upperSolid()->bodyMerger();
}

WbSolid *WbSolid::findSolid(const QString &name, const WbSolid *const exception) {
  if (this->name() == name && this != exception)
    return this;

  foreach (WbSolid *const solid, mSolidChildren) {
    WbSolid *const s = solid->findSolid(name, exception);
    if (s && s != exception)
      return s;
  }

  return NULL;
}

WbRobot *WbSolid::robot() const {
  if (!mHasSearchedRobot) {
    mRobot = WbNodeUtilities::findRobotAncestor(this);
    mHasSearchedRobot = true;
  }

  return mRobot;
}

// Returns true if all solid ancestors have no physics
bool WbSolid::belongsToStaticBasis() const {
  const WbSolid *s = this;

  while (s) {
    if (s->isDynamic())
      return false;
    s = s->upperSolid();
  }

  return true;
}

WbPhysics *WbSolid::physics() const {
  return static_cast<WbPhysics *>(mPhysics->value());
}

bool WbSolid::isSleeping() const {
  dBodyID b = bodyMerger();
  if (b)
    return !dBodyIsEnabled(b);
  return false;
}

// ODE encapsulated methods
void WbSolid::addForceAtPosition(const WbVector3 &force, const WbVector3 &position) {
  dBodyAddForceAtPos(bodyMerger(), force.x(), force.y(), force.z(), position.x(), position.y(), position.z());
}

void WbSolid::addTorque(const WbVector3 &torque) {
  dBodyAddTorque(bodyMerger(), torque.x(), torque.y(), torque.z());
}

// Selection management
void WbSolid::propagateSelection(bool selected) {
  if (wrenNode() && mIsPermanentlyKinematic) {
    const WbPropeller *const propeller = dynamic_cast<WbPropeller *>(parentNode());
    if (propeller) {
      const bool active = propeller->helix() == this;
      wr_node_set_visible(WR_NODE(wrenNode()), selected || active);
    }
  }

  select(selected);
  WbMatter::propagateSelection(selected);

  foreach (WbBasicJoint *const j, mJointChildren) {
    if (j->solidReference())
      continue;
    WbSolid *const solid = j->solidEndPoint();
    if (solid)
      solid->propagateSelection(selected);
  }

  WbBaseNode *const bo = boundingObject();
  if (bo)
    bo->propagateSelection(selected);
}

void WbSolid::setMatrixNeedUpdate() {
  WbNode *bo = boundingObject();
  WbGroup *g = dynamic_cast<WbGroup *>(bo);
  if (g)
    g->setMatrixNeedUpdate();

  WbPose::setMatrixNeedUpdate();
}

void WbSolid::reset(const QString &id) {
  // Suppress template regeneration while temporarily reverting to pre-hidden file values before re-applying
  // mHiddenKinematicParametersMap below.
  const ScopedCounterGuard applyingGuard(cApplyingHiddenKinematicParameters, !mHiddenKinematicParametersMap.isEmpty());

  WbMatter::reset(id);

  for (int i = 0; i < mImmersionProperties->size(); ++i)
    mImmersionProperties->item(i)->reset(id);
  WbNode *const p = mPhysics->value();
  if (p)
    p->reset(id);

  if (mJointParents.size() == 0) {
    setTranslation(translationFromFile(id));
    setRotation(rotationFromFile(id));
  }
  resetSingleSolidPhysics();
  resetContactPointsAndSupportPolygon();
  resetContactPoints();
  resetImmersions();

  // remove contact joints
  if (isSolidMerger()) {
    dBodyID b = body();
    int jointNumber = dBodyGetNumJoints(b);
    QVector<dJointID> joints(jointNumber);
    for (int i = 0; i < jointNumber; ++i)
      joints[i] = dBodyGetJoint(b, i);
    for (int i = 0; i < jointNumber; ++i) {
      if (dJointGetType(joints[i]) == dJointTypeContact) {
        dJointAttach(joints[i], 0, 0);
        dJointDestroy(joints[i]);
      }
    }
  }

  int counter = 0;
  restoreHiddenKinematicParameters(mHiddenKinematicParametersMap, counter);

  if (handleJerkIfNeeded())
    mMovedChildren.clear();
  else if (!mMovedChildren.isEmpty())
    childrenJerk();

  mListOfImmersions.clear();
}

void WbSolid::save(const QString &id) {
  WbMatter::save(id);
  if (isTopSolid())
    saveHiddenFieldValues();

  for (int i = 0; i < mImmersionProperties->size(); ++i)
    mImmersionProperties->item(i)->save(id);
  WbNode *const p = mPhysics->value();
  if (p)
    p->save(id);
}

// Recursive reset methods
// It resets the positions of all ODE dGeoms, static or not, based on the current translation and rotation fields
// It also resets the velocities of all dBodies to 0.0
void WbSolid::jerk(bool resetVelocities, bool rootJerk) {
  if (isSolidMerger())
    mSolidMerger->setGeomAndBodyPositions(resetVelocities, mJointParents.size() == 0 && !isTopSolid());
  else
    updateOdeGeomPosition();

  foreach (WbSolid *const solid, mSolidChildren)
    solid->jerk(resetVelocities, false);

  foreach (WbBasicJoint *const j, mJointChildren)
    j->updateOdeWorldCoordinates();

  if (isDynamic() && mJointParents.size() > 0 && rootJerk)
    emit positionChangedArtificially();
}

void WbSolid::notifyChildJerk(WbPose *childNode) {
  const WbNode *node = childNode->parentNode();
  while (node != this && node != NULL) {
    if (mMovedChildren.contains(dynamic_cast<const WbPose *>(node)))
      return;
    node = node->parentNode();
  }

  mMovedChildren.append(childNode);
}

void WbSolid::childrenJerk() {
  updateOdeGeomPosition();
  foreach (const WbPose *childNode, mMovedChildren) {
    QVector<WbSolid *> solidChildrenList;
    QVector<WbBasicJoint *> jointChildrenList;
    QVector<WbPropeller *> propellerChildrenList;
    collectSolidChildren(childNode, false, solidChildrenList, jointChildrenList, propellerChildrenList);

    foreach (WbSolid *const solid, solidChildrenList)
      solid->jerk(false, false);

    foreach (WbBasicJoint *const j, jointChildrenList)
      j->updateOdeWorldCoordinates();
  }
  mMovedChildren.clear();
}

void WbSolid::awake() {
  if (mSolidMerger && !mSolidMerger->isBodyArtificiallyDisabled())
    dBodyEnable(mSolidMerger->body());
  else
    WbWorld::instance()->awake();
}

void WbSolid::awakeSolids(WbGroup *group) {
  assert(group);

  WbSolid *const solid = dynamic_cast<WbSolid *>(group);
  if (solid) {
    dBodyID b = solid->body();

    if (b && dBodyIsEnabled(b))  // this body is enabled => all its children are enabled too
      return;

    if (b && solid->solidMerger() && !solid->solidMerger()->isBodyArtificiallyDisabled())
      dBodyEnable(b);
    if (solid->mHasDynamicSolidDescendant) {
      const QVector<WbSolid *> &sl = solid->solidChildren();
      for (int i = 0; i < sl.size(); ++i)
        awakeSolids(sl.at(i));
    }
  } else {  // Handles the case of non-Solid (possibly nested) Groups which are children of the root
    WbMFNode::Iterator it(group->children());
    while (it.hasNext()) {
      WbGroup *const g = dynamic_cast<WbGroup *>(it.next());
      if (g)
        awakeSolids(g);
    }
  }
}

void WbSolid::resetPhysics(bool recursive) {
  resetSingleSolidPhysics();

  // Recurses through all first level solid descendants
  if (recursive) {
    foreach (WbSolid *const solid, mSolidChildren)
      solid->resetPhysics();
  }
}

void WbSolid::resetSingleSolidPhysics() {
  // check for joints and disable all motors
  const int size = mJointChildren.size();
  for (int i = 0; i < size; ++i) {
    WbJoint *const j = dynamic_cast<WbJoint *>(mJointChildren[i]);
    if (j)
      j->resetPhysics();
  }

  mLinearVelocity->setValue(0.0, 0.0, 0.0);
  mAngularVelocity->setValue(0.0, 0.0, 0.0);

  if (isSolidMerger()) {
    dBodyID b = body();
    dBodySetLinearVel(b, 0.0, 0.0, 0.0);
    dBodySetAngularVel(b, 0.0, 0.0, 0.0);
    dBodySetForce(b, 0.0, 0.0, 0.0);
    dBodySetTorque(b, 0.0, 0.0, 0.0);
    if (!mSolidMerger->isBodyArtificiallyDisabled())
      dBodyEnable(b);
  }

  if (mJoint) {
    switch (dJointGetType(mJoint)) {
      case dJointTypeHinge2:
        dJointSetHinge2Param(mJoint, dParamFMax, 0.0);
        dJointSetHinge2Param(mJoint, dParamVel, 0.0);
        dJointSetHinge2Param(mJoint, dParamFMax2, 0.0);
        dJointSetHinge2Param(mJoint, dParamVel2, 0.0);
        break;
      case dJointTypeHinge:
        dJointSetHingeParam(mJoint, dParamFMax, 0.0);
        dJointSetHingeParam(mJoint, dParamVel, 0.0);
        break;
      case dJointTypeSlider:
        dJointSetSliderParam(mJoint, dParamFMax, 0.0);
        dJointSetSliderParam(mJoint, dParamVel, 0.0);
        break;
      case dJointTypeBall:
        dJointSetBallParam(mJoint, dParamFMax, 0.0);
        dJointSetBallParam(mJoint, dParamVel, 0.0);
        dJointSetBallParam(mJoint, dParamFMax2, 0.0);
        dJointSetBallParam(mJoint, dParamVel2, 0.0);
        dJointSetBallParam(mJoint, dParamFMax3, 0.0);
        dJointSetBallParam(mJoint, dParamVel3, 0.0);
        break;
      default:  // only the above joint types are currently implemented in Webots
        break;
    }
  }
}

void WbSolid::pausePhysics(bool resumeAutomatically) {
  if (resumeAutomatically)
    mResetPhysicsInStep = true;

  if (mSolidMerger)
    mSolidMerger->setBodyArtificiallyDisabled(true);

  foreach (WbSolid *const solid, mSolidChildren)
    solid->pausePhysics();
}

void WbSolid::resumePhysics() {
  resetSingleSolidPhysics();
  if (mSolidMerger)
    mSolidMerger->setBodyArtificiallyDisabled(false);

  foreach (WbSolid *const solid, mSolidChildren)
    solid->resumePhysics();
}

///////////////////////////////
// Contact Points Management //
///////////////////////////////

const QVector<WbVector3> &WbSolid::computedContactPoints(bool includeDescendants) {
  extractContactPoints();
  connect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this, &WbSolid::resetContactPoints,
          Qt::UniqueConnection);
  return includeDescendants ? mGlobalListOfContactPoints : mListOfContactPoints;
}

const QVector<const WbSolid *> &WbSolid::computedSolidPerContactPoints() {
  extractContactPoints();
  connect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this, &WbSolid::resetContactPoints,
          Qt::UniqueConnection);
  return mSolidPerContactPoints;
}

void WbSolid::extractContactPoints() {
  if (mHasExtractedContactPoints)
    return;

  const WbWorld *const world = WbWorld::instance();
  const QList<WbOdeContact> &fullList = world->odeContacts();
  const int size = fullList.size();

  for (int i = 0; i < size; ++i) {
    const dContactGeom &cg = fullList.at(i).contactGeom();
    const WbOdeGeomData *const odeGeomData1 = static_cast<WbOdeGeomData *>(dGeomGetData(cg.g1));
    const WbOdeGeomData *const odeGeomData2 = static_cast<WbOdeGeomData *>(dGeomGetData(cg.g2));
    const WbSolid *const s1 = odeGeomData1->solid();
    const WbSolid *const s2 = odeGeomData2->solid();

    if (s1 == this || s2 == this) {
      const double *const pos = cg.pos;
      const WbVector3 v(pos[0], pos[1], pos[2]);
      mListOfContactPoints.append(v);
    }

    if (s1->topSolid() == this || s2->topSolid() == this) {
      const double *const pos = cg.pos;
      const WbVector3 v(pos[0], pos[1], pos[2]);
      mGlobalListOfContactPoints.append(v);
      if (s1->topSolid() == this)
        mSolidPerContactPoints.append(s1);
      else
        mSolidPerContactPoints.append(s2);
      // stores the smallest y-coordinate of all contact points
      const double downProjection = v.dot(world->worldInfo()->upVector());
      if (downProjection < mY)
        mY = downProjection;
    }
  }

  mHasExtractedContactPoints = true;
}

void WbSolid::extractImmersions() {
  assert(isDynamic());
  if (mHasExtractedImmersions)
    return;

  const WbWorld *const world = WbWorld::instance();
  const QList<dImmersionGeom> &fullList = world->immersionGeoms();
  const int size = fullList.size();

  for (int i = 0; i < size; ++i) {
    const dImmersionGeom &ig = fullList.at(i);
    const WbOdeGeomData *const odeGeomData = static_cast<WbOdeGeomData *>(dGeomGetData(ig.g1));
    const WbSolid *const s = odeGeomData->solid();

    if (s == this)
      mListOfImmersions.append(ig);
  }

  mHasExtractedImmersions = true;
}

// Computes the support polygon of the robot if needed
const WbPolygon &WbSolid::supportPolygon() {
  const WbWorldInfo *const worldInfo = WbWorld::instance()->worldInfo();
  if (!mSupportPolygonNeedsUpdate)
    return mSupportPolygon;

  extractContactPoints();
  const int numberOfContactPoints = mGlobalListOfContactPoints.size();
  const WbVector3 &eastVector = worldInfo->eastVector();
  const WbVector3 &northVector = worldInfo->northVector();
  // Rules out 4 trivial cases
  if (numberOfContactPoints <= 3) {
    assert(mSupportPolygon.size() >= numberOfContactPoints);
    for (int i = 0; i < numberOfContactPoints; ++i) {
      const WbVector3 &v = mGlobalListOfContactPoints.at(i);
      mSupportPolygon[i].setXy(v.dot(northVector), v.dot(eastVector));
    }
    mSupportPolygon.setActualSize(numberOfContactPoints);
    return mSupportPolygon;
  }

  // From now on, the robot has at least 4 contact points
  QVector<WbVector2> listOfProjectedContactPoints(numberOfContactPoints);
  // Projects contact points onto a plane orthogonal to the down direction
  for (int i = 0; i < numberOfContactPoints; ++i) {
    const WbVector3 &v = mGlobalListOfContactPoints.at(i);
    listOfProjectedContactPoints[i].setXy(v.dot(northVector), v.dot(eastVector));
  }

  // Gets the indices of points in the convex hull of the projected contact points
  QVector<int> listOfIndices(numberOfContactPoints);
  const int supportPolygonSize = WbMathsUtilities::twoStepsConvexHull(listOfProjectedContactPoints, listOfIndices);

  // Resizes the support polygon only if the number of vertices has increased
  if (supportPolygonSize > mSupportPolygon.size())
    mSupportPolygon.resize(supportPolygonSize);
  mSupportPolygon.setActualSize(supportPolygonSize);

  // Extracts the support polygon from the projected contact points
  for (int i = 0; i < supportPolygonSize; ++i)
    mSupportPolygon[i] = listOfProjectedContactPoints.at(listOfIndices.at(i));

  // For optimization
  mSupportPolygonNeedsUpdate = false;

  return mSupportPolygon;
}

void WbSolid::deleteSupportPolygonRepresentation() {
  delete mSupportPolygonRepresentation;
  mSupportPolygonRepresentation = NULL;
}

// Creates or destroys the graphical support polygon of the solid according to menu actions: the solid must be a top solid
bool WbSolid::showSupportPolygonRepresentation(bool enabled) {
  if (mIsKinematic || !isTopLevel()) {
    if (enabled)
      info(tr("A top Solid with a non-NULL Physics node has to be chosen rather."));
    return false;
  }
  mSupportPolygonRepresentationIsEnabled = enabled;

  if (enabled) {
    if (!mSupportPolygonRepresentation) {
      mSupportPolygonRepresentation = new WbSupportPolygonRepresentation();
      mSupportPolygonNeedsUpdate = true;
    }
    if (mSupportPolygon.size() < 4)
      // minimum expected size to rule out trivial cases
      mSupportPolygon.resize(4);
    connect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this,
            &WbSolid::refreshSupportPolygonRepresentation, Qt::UniqueConnection);
    connect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this,
            &WbSolid::resetContactPointsAndSupportPolygon, Qt::UniqueConnection);
    mSupportPolygonRepresentation->show(true);
    wr_node_set_visible(WR_NODE(mGlobalCenterOfMassTransform), true);
    refreshSupportPolygonRepresentation();
    updateLineScale();
  } else {
    if (mSupportPolygonRepresentation) {
      disconnect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this,
                 &WbSolid::refreshSupportPolygonRepresentation);
      disconnect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this,
                 &WbSolid::resetContactPointsAndSupportPolygon);
      if (WbSimulationState::instance()->isFast() || !WbSimulationState::instance()->isRendering())
        deleteSupportPolygonRepresentation();
      else {
        mSupportPolygonRepresentation->show(false);
        wr_node_set_visible(WR_NODE(mGlobalCenterOfMassTransform), false);
      }
    }
  }

  return true;
}

// Shows or hides the graphical 'global' center of mass of the solid according to menu actions
bool WbSolid::showGlobalCenterOfMassRepresentation(bool enabled) {
  if (mIsKinematic) {
    if (enabled)
      info(tr("A Solid with a non-NULL Physics node must be chosen."));
    return false;
  }
  mGlobalCenterOfMassRepresentationIsEnabled = enabled;

  if (enabled) {
    connect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this,
            &WbSolid::refreshGlobalCenterOfMassRepresentation, Qt::UniqueConnection);
    wr_node_set_visible(WR_NODE(mGlobalCenterOfMassTransform), true);
    refreshGlobalCenterOfMassRepresentation();
  } else {
    disconnect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this,
               &WbSolid::refreshGlobalCenterOfMassRepresentation);
    wr_node_set_visible(WR_NODE(mGlobalCenterOfMassTransform), false);
  }

  return true;
}

// Shows or hides the graphical center of buoyancy of the solid according to menu actions
bool WbSolid::showCenterOfBuoyancyRepresentation(bool enabled) {
  if (mIsKinematic) {
    if (enabled)
      info(tr("A Solid with a non-NULL Physics node must be chosen."));
    return false;
  }
  mCenterOfBuoyancyRepresentationIsEnabled = enabled;

  if (enabled) {
    connect(WbSimulationState::instance(), &WbSimulationState::physicsStepEnded, this,
            &WbSolid::refreshCenterOfBuoyancyRepresentation, Qt::UniqueConnection);
    refreshCenterOfBuoyancyRepresentation();
  } else {
    disconnect(WbSimulationState::instance(), &WbSimulationState::physicsStepEnded, this,
               &WbSolid::refreshCenterOfBuoyancyRepresentation);
    wr_node_set_visible(WR_NODE(mCenterOfBuoyancyTransform), false);
  }

  return true;
}

void WbSolid::refreshPhysicsRepresentation() {
  if (mSupportPolygonRepresentationIsEnabled)
    refreshSupportPolygonRepresentation();
  else if (mGlobalCenterOfMassRepresentationIsEnabled)
    refreshGlobalCenterOfMassRepresentation();

  if (mCenterOfBuoyancyRepresentationIsEnabled)
    refreshCenterOfBuoyancyRepresentation();

  // propagate change to ancestors
  emit physicsPropertiesChanged();
}

// Redraws the support polygon of the solid after each physics step when required by the menu options
void WbSolid::refreshSupportPolygonRepresentation() {
  const WbVector3 &c = computedGlobalCenterOfMass();
  float position[3];
  c.toFloatArray(position);
  wr_transform_set_position(mGlobalCenterOfMassTransform, position);
  const WbWorldInfo *const worldInfo = WbWorld::instance()->worldInfo();
  const WbVector3 b[3] = {worldInfo->northVector(), worldInfo->upVector(), worldInfo->eastVector()};
  const WbPolygon &p = supportPolygon();
  mSupportPolygonRepresentation->draw(p, mY, c, b);
}

// Redraws the global center of mass of the solid after each physics step when required by the menu options
void WbSolid::refreshGlobalCenterOfMassRepresentation() {
  if (mSupportPolygonRepresentationIsEnabled)
    return;

  float position[3];
  computedGlobalCenterOfMass().toFloatArray(position);
  wr_transform_set_position(mGlobalCenterOfMassTransform, position);
}

// Redraws the center of buoyancy of the solid after each physics step when required by the menu options
void WbSolid::refreshCenterOfBuoyancyRepresentation() {
  connect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this, &WbSolid::resetImmersions,
          Qt::UniqueConnection);
  extractImmersions();
  if (mListOfImmersions.size() > 0) {
    updateCenterOfBuoyancy();
    wr_node_set_visible(WR_NODE(mCenterOfBuoyancyTransform), true);
    float position[3];
    mCenterOfBuoyancy.toFloatArray(position);
    wr_transform_set_position(mCenterOfBuoyancyTransform, position);
  } else
    wr_node_set_visible(WR_NODE(mCenterOfBuoyancyTransform), false);
}

unsigned char WbSolid::staticBalance() {
  const WbVector3 &c = computedGlobalCenterOfMass();
  const WbPolygon &p = supportPolygon();
  const WbWorldInfo *const wi = WbWorld::instance()->worldInfo();
  const double globalComX = c.dot(wi->northVector());
  const double globalComZ = c.dot(wi->eastVector());
  const bool stable = p.contains(globalComX, globalComZ);
  return stable;
}

void WbSolid::resetContactPointsAndSupportPolygon() {
  mGlobalListOfContactPoints.resize(0);
  mSolidPerContactPoints.resize(0);
  mY = numeric_limits<double>::max();
  mSupportPolygonNeedsUpdate = true;
  mHasExtractedContactPoints = false;
}

void WbSolid::resetContactPoints() {
  mListOfContactPoints.resize(0);
  mGlobalListOfContactPoints.resize(0);
  mSolidPerContactPoints.resize(0);
  mHasExtractedContactPoints = false;
  disconnect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this, &WbSolid::resetContactPoints);
}

void WbSolid::resetImmersions() {
  mListOfImmersions.resize(0);
  mHasExtractedImmersions = false;
  disconnect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this, &WbSolid::resetImmersions);
}

void WbSolid::onSimulationModeChanged() {
  if (WbSimulationState::instance()->isFast() || !WbSimulationState::instance()->isRendering()) {
    if (mSupportPolygonRepresentation && !mSupportPolygonRepresentationIsEnabled) {
      deleteSupportPolygonRepresentation();
      disconnect(WbSimulationState::instance(), &WbSimulationState::physicsStepStarted, this,
                 &WbSolid::refreshSupportPolygonRepresentation);
    }
  }
}

void WbSolid::updateGraphicalGlobalCenterOfMass() {
  if (mIsKinematic)
    return;

  if (mSupportPolygonRepresentationIsEnabled || mGlobalCenterOfMassRepresentationIsEnabled) {
    float globalCenterOfMassRelativePosition[3];
    // Place center of mass relative to its position
    globalCenterOfMass().toFloatArray(globalCenterOfMassRelativePosition);
    wr_transform_set_position(mGlobalCenterOfMassTransform, globalCenterOfMassRelativePosition);
  }
}

void WbSolid::resetPhysicsIfRequired(bool changedFromSupervisor) {
  if (!changedFromSupervisor) {
    // For now, only the position modifications done by the user should reset the physics.
    resetPhysics();
  }

  WbViewpoint *viewpoint = WbWorld::instance()->viewpoint();
  if (viewpoint->followedSolid() == this)
    viewpoint->updateFollowSolidState();
}

// Collision and sleep flags management

void WbSolid::propagateBoundingObjectMaterialUpdate(bool onSelection) {
  // Recurses through all first level solid descendants
  foreach (WbSolid *const solid, mSolidChildren)
    solid->propagateBoundingObjectMaterialUpdate(onSelection);

  WbBaseNode *const bo = boundingObject();
  if (!bo)
    return;

  const bool isAsleep = isSleeping();
  const bool triggerChange = mBoundingObjectHasChanged || onSelection;

  // Update with current collision and sleep flags
  if (triggerChange) {
    if (isAsleep)
      bo->setSleepMaterial();
    else
      bo->updateCollisionMaterial(true, onSelection);

    updateSleepFlag();
    return;
  }

  const bool sleepHasChanged = mWasSleeping != isAsleep;
  mWasSleeping = isAsleep;

  // Optimized update with previous and current flags
  if (isAsleep) {
    if (sleepHasChanged)
      bo->setSleepMaterial();
    updateSleepFlag();
    return;
  } else
    bo->updateCollisionMaterial(sleepHasChanged, onSelection);

  updateSleepFlag();
}

void WbSolid::updateSleepFlag() {
  WbMatter::updateSleepFlag();
}

void WbSolid::displayWarning() {
  dBodyID b = bodyMerger();
  if (b) {
    dMass m;
    dBodyGetMass(b, &m);

    double inertialMatrixDiagonalMin = qMin(m.I[0], qMin(m.I[5], m.I[10]));
    double inertialMatrixDiagonalMax = qMax(m.I[0], qMax(m.I[5], m.I[10]));

    // To reproduce this, just play with a cylinder of h=0.125, r=0.0075
    // http://www.gamedev.net/topic/355556-problem-with-ode-and-small-numbers/

    if (inertialMatrixDiagonalMin > 0.0 &&
        // inertialMatrixDiagonalMax > 0.0 && // this is ensured
        inertialMatrixDiagonalMin < 1.0e-5 &&                         // light object : this threshold is empirical
        inertialMatrixDiagonalMax / inertialMatrixDiagonalMin > 15.0  // oblong object : this threshold is empirical
    )
      parsingWarn(tr("Webots has detected that this solid is light and oblong according to its inertia matrix. "
                     "This belongs in the physics edge cases, and can imply weird physical results. "
                     "Increasing the weight of the object or reducing its eccentricity are recommended."));
  }
}

/////////////////////////////////////////////
//  Collecting names of Solid descendants  //
/////////////////////////////////////////////

void WbSolid::collectSolidDescendantNames(QStringList &items, const WbSolid *const solidException) const {
  if (this != solidException)
    items << name();

  // Recurses through all first level solid descendants
  foreach (const WbSolid *const solid, mSolidChildren)
    solid->collectSolidDescendantNames(items, solidException);
}

//////////////////////////////////////////////////////////////////
//  Collecting kinematic hidden parameters of Solid descendants //
//////////////////////////////////////////////////////////////////

void WbSolid::collectHiddenKinematicParameters(HiddenKinematicParametersMap &map, int &counter) const {
  const bool merger = isSolidMerger();
  const WbVector3 *t = NULL;
  const WbRotation *r = NULL;
  const WbVector3 *l = NULL;
  const WbVector3 *a = NULL;
  bool copyTranslation = false;
  bool copyRotation = false;
  WbVector3 translationToBeCopied;
  WbRotation rotationToBeCopied;

  if (mSolidMerger == NULL || merger) {
    // TODO: implement an mIsVisible flag in WbNode for sake of efficiency
    const WbBasicJoint *parentJoint = jointParent();
    if (parentJoint) {
      // remove unquantified ODE effects on the endPoint Solid
      parentJoint->computeEndPointSolidPositionFromParameters(translationToBeCopied, rotationToBeCopied);
      // Note:
      //   This is an exception to the global double precision which is not sufficient here,
      //   because the accumulated error is big in computeEndPointSolidPositionFromParameters().
      //   cf. https://github.com/omichel/webots-dev/issues/6512
      if (!translationToBeCopied.almostEquals(translationFromFile(stateId()),
                                              100000.0 * std::numeric_limits<double>::epsilon()) &&
          !isTranslationFieldVisible())
        copyTranslation = true;
      if (!rotationToBeCopied.almostEquals(rotationFromFile(stateId()), 100000.0 * std::numeric_limits<double>::epsilon()) &&
          !isRotationFieldVisible())
        copyRotation = true;
    } else {
      if (translation() != translationFromFile(stateId()) && !isTranslationFieldVisible())
        t = &translation();
      if (rotation() != rotationFromFile(stateId()) && !isRotationFieldVisible())
        r = &rotation();
    }

    if (merger) {
      const dBodyID b = mSolidMerger->body();
      const dReal *lArray = dBodyGetLinearVel(b);
      if (!WbMathsUtilities::isZeroVector3(lArray))
        l = new WbVector3(lArray);
      const dReal *aArray = dBodyGetAngularVel(b);
      if (!WbMathsUtilities::isZeroVector3(aArray))
        a = new WbVector3(aArray);
    }
  }

  PositionMap positions;
  const int size = mJointChildren.size();
  for (int i = 0; i < size; ++i) {
    const WbJoint *const j = dynamic_cast<WbJoint *>(mJointChildren[i]);
    if (j) {
      WbVector3 v(NAN, NAN, NAN);

      // TODO: implement an mIsVisible flag in WbNode for sake of efficiency
      const WbJointParameters *const p = j->parameters();
      if ((p == NULL || !WbVrmlNodeUtilities::isVisible(p->findField("position"))) && j->position() != j->initialPosition())
        v[0] = j->position();

      if (j->nodeType() == WB_NODE_HINGE_2_JOINT || j->nodeType() == WB_NODE_BALL_JOINT) {
        const WbJointParameters *const p2 = j->parameters2();
        if ((p2 == NULL || !WbVrmlNodeUtilities::isVisible(p2->findField("position"))) &&
            j->position(2) != j->initialPosition(2))
          v[1] = j->position(2);
      }

      if (j->nodeType() == WB_NODE_BALL_JOINT) {
        const WbJointParameters *const p3 = j->parameters3();
        if ((p3 == NULL || !WbVrmlNodeUtilities::isVisible(p3->findField("position"))) &&
            j->position(3) != j->initialPosition(3))
          v[2] = j->position(3);
      }

      if (!std::isnan(v[0]) || !std::isnan(v[1]) || !std::isnan(v[2]))
        positions.insert(i, new WbVector3(v));
    }
  }

  PositionMap *const p = positions.size() > 0 ? new PositionMap(positions) : NULL;

  if (t || r || p || l || a || copyTranslation || copyRotation) {
    HiddenKinematicParameters *hkp = new HiddenKinematicParameters(t, r, p, l, a);
    if (copyTranslation)
      hkp->createTranslation(translationToBeCopied[0], translationToBeCopied[1], translationToBeCopied[2]);
    if (copyRotation)
      hkp->createRotation(rotationToBeCopied[0], rotationToBeCopied[1], rotationToBeCopied[2], rotationToBeCopied[3]);
    map.insert(counter, hkp);
  }

  ++counter;

  // Recurses through all first level solid descendants
  foreach (const WbSolid *const solid, mSolidChildren)
    solid->collectHiddenKinematicParameters(map, counter);
}

///////////////////
// Hidden fields //
///////////////////

void WbSolid::saveHiddenFieldValues() const {
  if (isSolidMerger()) {
    const dBodyID b = mSolidMerger->body();
    const double *const l = dBodyGetLinearVel(b);
    const double *const a = dBodyGetAngularVel(b);
    mLinearVelocity->setValue(l[0], l[1], l[2]);
    mAngularVelocity->setValue(a[0], a[1], a[2]);
  }
}

////////////////////////
//  Kinematic solids  //
////////////////////////

void WbSolid::enable(bool enabled, bool ode) {
  assert(mIsKinematic);

  wr_node_set_visible(WR_NODE(wrenNode()), enabled);

  if (ode) {
    const dGeomID g = odeGeom();
    if (g) {
      dSpaceID space = WbOdeContext::instance()->space();
      const bool hasSpace = dGeomGetSpace(g) != NULL;
      if (enabled) {
        if (!hasSpace)
          dSpaceAdd(space, g);
      } else if (hasSpace)
        dSpaceRemove(space, g);
    }
  }
}

void WbSolid::exportUrdfShape(WbWriter &writer, const QString &geometry, const WbPose *pose, const WbVector3 &offset) const {
  const QStringList element = QStringList() << "visual"
                                            << "collision";
  for (int j = 0; j < element.size(); ++j) {
    writer.increaseIndent();
    writer.indent();
    writer << QString("<%1>\n").arg(element[j]);
    writer.increaseIndent();
    if (pose != this || !offset.isNull()) {
      WbVector3 translation = pose->translation() + offset;
      WbRotation rotation = pose->rotation();
      writer.indent();
      if (pose == this) {
        rotation = WbRotation(0.0, 1.0, 0.0, 0.0);
        translation = offset;
      }
      writer << QString("<origin xyz=\"%1\" rpy=\"%2\"/>\n")
                  .arg(translation.toString(WbPrecision::FLOAT_ROUND_6))
                  .arg(rotation.toMatrix3().toEulerAnglesZYX().toString(WbPrecision::FLOAT_ROUND_6));
    }
    writer.indent();
    writer << "<geometry>\n";
    writer.increaseIndent();
    writer.indent();
    writer << geometry;
    writer.decreaseIndent();
    writer.indent();
    writer << "</geometry>\n";
    writer.decreaseIndent();
    writer.indent();
    writer << QString("</%1>\n").arg(element[j]);
    writer.decreaseIndent();
  }
}

void WbSolid::exportUrdfInertial(WbWriter &writer) const {
  if (!isDynamic() || !mOdeMass || mOdeMass->mass <= 0.0)
    return;

  // mOdeMass is the mass simulated by ODE: its center of mass is expressed in the solid frame and its inertia matrix is
  // computed about the origin of the solid frame, while URDF expects the inertia matrix about the center of mass
  const double m = mOdeMass->mass;
  const WbVector3 c(mOdeMass->c[0], mOdeMass->c[1], mOdeMass->c[2]);
  const dReal *const I = mOdeMass->I;                                 // 3x4 matrix
  double inertia[6] = {I[0] - m * (c.y() * c.y() + c.z() * c.z()),    // ixx
                       I[1] + m * c.x() * c.y(),                      // ixy
                       I[2] + m * c.x() * c.z(),                      // ixz
                       I[5] - m * (c.x() * c.x() + c.z() * c.z()),    // iyy
                       I[6] + m * c.y() * c.z(),                      // iyz
                       I[10] - m * (c.x() * c.x() + c.y() * c.y())};  // izz
  // remove the round-off errors of the products of inertia
  const double scale = fabs(inertia[0]) + fabs(inertia[3]) + fabs(inertia[5]);
  for (const int i : {1, 2, 4}) {
    if (fabs(inertia[i]) < 1e-12 * scale)
      inertia[i] = 0.0;
  }

  writer.increaseIndent();
  writer.indent();
  writer << "<inertial>\n";
  writer.increaseIndent();
  writer.indent();
  writer << QString("<origin xyz=\"%1\" rpy=\"0 0 0\"/>\n")
              .arg((c + writer.urdfLinkOffset(this)).toString(WbPrecision::FLOAT_ROUND_6));
  writer.indent();
  writer << QString("<mass value=\"%1\"/>\n").arg(WbPrecision::doubleToString(m, WbPrecision::FLOAT_MAX));
  writer.indent();
  writer << QString("<inertia ixx=\"%1\" ixy=\"%2\" ixz=\"%3\" iyy=\"%4\" iyz=\"%5\" izz=\"%6\"/>\n")
              .arg(WbPrecision::doubleToString(inertia[0], WbPrecision::FLOAT_MAX))
              .arg(WbPrecision::doubleToString(inertia[1], WbPrecision::FLOAT_MAX))
              .arg(WbPrecision::doubleToString(inertia[2], WbPrecision::FLOAT_MAX))
              .arg(WbPrecision::doubleToString(inertia[3], WbPrecision::FLOAT_MAX))
              .arg(WbPrecision::doubleToString(inertia[4], WbPrecision::FLOAT_MAX))
              .arg(WbPrecision::doubleToString(inertia[5], WbPrecision::FLOAT_MAX));
  writer.decreaseIndent();
  writer.indent();
  writer << "</inertial>\n";
  writer.decreaseIndent();
}

bool WbSolid::exportNodeHeader(WbWriter &writer) const {
  if (writer.isUrdf()) {
    const bool ret = WbMatter::exportNodeHeader(writer);
    if (!ret) {
      if (boundingObject()) {
        // the bounding object itself can be a geometry
        QList<WbNode *> nodes = QList<WbNode *>() << boundingObject() << boundingObject()->subNodes(true);
        for (int i = 0; i < nodes.size(); ++i) {
          const WbNode *node = nodes[i];
          const WbCylinder *cylinder = dynamic_cast<const WbCylinder *>(node);
          const WbBox *box = dynamic_cast<const WbBox *>(node);
          const WbSphere *sphere = dynamic_cast<const WbSphere *>(node);
          const WbCapsule *capsule = dynamic_cast<const WbCapsule *>(node);
          if (box || cylinder || sphere || capsule) {
            const WbPose *pose = WbNodeUtilities::findUpperPose(node);
            QList<std::pair<QString, WbVector3>> geometries;  // string of the geometry and its offset

            if (box) {
              std::pair<QString, WbVector3> pair;
              pair.first = QString("<box size=\"%1 %2 %3\"/>\n").arg(box->size().x()).arg(box->size().y()).arg(box->size().z());
              geometries << pair;
            } else if (cylinder) {
              std::pair<QString, WbVector3> pair;
              pair.first = QString("<cylinder radius=\"%1\" length=\"%2\"/>\n").arg(cylinder->radius()).arg(cylinder->height());
              geometries << pair;
            } else if (capsule) {
              std::pair<QString, WbVector3> pair;
              pair.first = QString("<cylinder radius=\"%1\" length=\"%2\"/>\n").arg(capsule->radius()).arg(capsule->height());
              geometries << pair;
              pair.first = QString("<sphere radius=\"%1\"/>\n").arg(capsule->radius());
              pair.second = WbVector3(0.0, 0.0, 0.5 * capsule->height());  // a Capsule is aligned along its z-axis
              if (pose && pose != this)
                pair.second = pose->rotation().toMatrix3() * pair.second;
              geometries << pair;
              pair.first = QString("<sphere radius=\"%1\"/>\n").arg(capsule->radius());
              pair.second = WbVector3(0.0, 0.0, -0.5 * capsule->height());  // a Capsule is aligned along its z-axis
              if (pose && pose != this)
                pair.second = pose->rotation().toMatrix3() * pair.second;
              geometries << pair;
            } else if (sphere) {
              std::pair<QString, WbVector3> pair;
              pair.first = QString("<sphere radius=\"%1\"/>\n").arg(sphere->radius());
              geometries << pair;
            } else
              assert(false);
            for (int j = 0; j < geometries.size(); ++j)
              exportUrdfShape(writer, geometries[j].first, pose, geometries[j].second + writer.urdfLinkOffset(this));
          }
        }
      }
      exportUrdfInertial(writer);
    }
    return ret;
  }

  return WbMatter::exportNodeHeader(writer);
}

void WbSolid::exportNodeFooter(WbWriter &writer) const {
  if (writer.isW3d() && boundingObject())
    boundingObject()->exportBoundingObjectToW3d(writer);

  WbMatter::exportNodeFooter(writer);
}
