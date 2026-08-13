#ifndef _MEI_TIAN_DOU_YAO_MAI_YI_BIAN_SB_LINGDAO_
#define _MEI_TIAN_DOU_YAO_MAI_YI_BIAN_SB_LINGDAO_

struct NavListItem
{
    float x;

    float y;

    float yaw;

    struct NavListItem* next;

    struct NavListItem* prve;

};

#define NAV_NODE_INIT(x_val, y_val) { .x = (x_val), .y = (y_val), .yaw = 0.0f, .next = NULL, .prve = NULL }


struct NavListItem* CreateNavListItemDynamic(void);
void InserveNodeBetween(struct NavListItem* pre,struct NavListItem* new,struct NavListItem* next);
void AddNavListItemTail(struct NavListItem* phead,struct NavListItem* new);
void AddNavListItemHead(struct NavListItem* phead,struct NavListItem* new);
void CreateNavListItemStatic(struct NavListItem* p);

#endif
