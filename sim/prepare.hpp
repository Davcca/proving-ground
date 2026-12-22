#pragma once
#include <cstddef>
#include <type_traits>
#if defined(__APPLE__)
#include <dispatch/dispatch.h>
#endif

namespace pg {
// Only for independent geometry outside integration. Each item owns its
// destination, and the next pass starts after all writes are complete.
// Callers must handle any allocation errors inside their own work item.
template<class Work>
void prepareGeometry(int jobs,Work work){
    static_assert(std::is_nothrow_invocable_v<Work,int>);
#if defined(__APPLE__)
    if(jobs>1){
        // The SDK macro expands to the Clang _Nonnull extension.
        dispatch_apply_f(size_t(jobs),__extension__ DISPATCH_APPLY_AUTO,&work,[](void* context,size_t i){
            (*static_cast<Work*>(context))(int(i));
        });
        return;
    }
#endif
    for(int i=0;i<jobs;i++)work(i);
}
} // namespace pg
