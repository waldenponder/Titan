#pragma once

#include <TopoDS_Shape.hxx>
#include <osg/Geode>
#include <osg/Vec4>
#include <string>

osg::ref_ptr<osg::Geode> toOsg(const TopoDS_Shape& shape,
                              const osg::Vec4& color, const std::string& name);

// Converts a prototype already triangulated by MeshUnique.
osg::ref_ptr<osg::Geode> meshedToOsg(const TopoDS_Shape& shape,
                                    const osg::Vec4& color, const std::string& name);
