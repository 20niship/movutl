#include <movutl/asset/group.hpp>
#include <movutl/asset/project.hpp>

namespace mu {

Ref<GroupEntt> GroupEntt::Create(const char* name) {
  auto g  = cutil::make_ref<GroupEntt>();
  g->name = name;
  Project::AddEntity(g);
  return g;
}

} // namespace mu
