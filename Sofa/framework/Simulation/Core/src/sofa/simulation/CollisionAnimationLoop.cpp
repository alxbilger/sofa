/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#include <sofa/simulation/CollisionAnimationLoop.h>

#include <sofa/simulation/events/AnimateBeginEvent.h>
#include <sofa/simulation/events/AnimateEndEvent.h>
#include <sofa/simulation/PropagateEventVisitor.h>
#include <sofa/simulation/CollisionVisitor.h>
#include <sofa/simulation/events/CollisionBeginEvent.h>
#include <sofa/simulation/events/CollisionEndEvent.h>
#include <sofa/simulation/MechanicalVisitor.h>
#include <sofa/simulation/events/IntegrateBeginEvent.h>
#include <sofa/simulation/events/IntegrateEndEvent.h>
#include <sofa/helper/ScopedAdvancedTimer.h>
#include <sofa/core/ConstraintOrder.h>
#include <sofa/core/ConstraintParams.h>

#include <sofa/simulation/mechanicalvisitor/MechanicalIntegrationVisitor.h>
using sofa::simulation::mechanicalvisitor::MechanicalIntegrationVisitor;

#include <cstdlib>



namespace sofa
{

namespace simulation
{


CollisionAnimationLoop::CollisionAnimationLoop()
: d_constraintsStateVariables(initData(&d_constraintsStateVariables , ConstraintsStateVariables("posVel"), "constraintsStateVariables", "State variables on which the constraints are expressed and corrected: position only (statics), position and velocity, or velocity only"))
{}

CollisionAnimationLoop::~CollisionAnimationLoop()
{}



void CollisionAnimationLoop::preCollisionComputation(const core::ExecParams *params)
{
    SCOPED_TIMER("CollisionBeginEvent");
    CollisionBeginEvent evBegin;
    PropagateEventVisitor eventPropagation( params, &evBegin);
    eventPropagation.execute(getContext());
}

void CollisionAnimationLoop::internalCollisionComputation(const core::ExecParams *params)
{
    SCOPED_TIMER("CollisionVisitor");
    CollisionVisitor act(params);
    act.setTags(this->getTags());
    act.execute(getContext());
}

void CollisionAnimationLoop::postCollisionComputation(const core::ExecParams *params)
{
    SCOPED_TIMER("CollisionEndEvent");
    CollisionEndEvent evEnd;
    PropagateEventVisitor eventPropagation( params, &evEnd);
    eventPropagation.execute(getContext());
}

void CollisionAnimationLoop::computeCollision(const core::ExecParams* params)
{
    dmsg_info() <<"CollisionAnimationLoop::computeCollision()" ;

    preCollisionComputation(params);
    internalCollisionComputation(params);
    postCollisionComputation(params);
}

void CollisionAnimationLoop::integrate(const core::ExecParams* params, SReal dt)
{

    {
        IntegrateBeginEvent evBegin;
        PropagateEventVisitor eventPropagation( params, &evBegin);
        eventPropagation.execute(getContext());
    }

    MechanicalIntegrationVisitor act( params, dt );
    act.setTags(this->getTags());
    act.execute( getContext() );

    {
        IntegrateEndEvent evBegin;
        PropagateEventVisitor eventPropagation( params, &evBegin);
        eventPropagation.execute(getContext());
    }
}

void CollisionAnimationLoop::setupConstraintOrder(core::ConstraintParams & cparams) const
{
    switch (d_constraintsStateVariables.getValue())
    {
        case ConstraintsStateVariables("pos"):
            cparams.setOrder(core::ConstraintOrder::POS);
            break;
        case ConstraintsStateVariables("posVel"):
            cparams.setOrder(core::ConstraintOrder::POS_AND_VEL);
            break;
        case ConstraintsStateVariables("vel"):
            cparams.setOrder(core::ConstraintOrder::VEL);
            break;
    }
}


const CollisionAnimationLoop::Solvers& CollisionAnimationLoop::getSolverSequence()
{
    simulation::Node* gnode = dynamic_cast<simulation::Node*>( getContext() );
    assert( gnode );
    return gnode->integrationScheme;
}

} // namespace simulation

} // namespace sofa
