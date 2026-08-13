#include "nav.h"
#include "nav_list.h"
#include <stdint.h>
#include <stddef.h>

#define MAX_NAV_LIST_ITEM 15
static struct NavListItem SBNAVPOOL[MAX_NAV_LIST_ITEM] = {0};
static uint8_t is_used[MAX_NAV_LIST_ITEM] = {0};  

 /**
  * @brief Create a Nav List object Dynamicly;
  * 
  * @return struct NavListItem* 
  */
struct NavListItem* CreateNavListItemDynamic(void)
{
    struct NavListItem* p;
    for(int i = 0;i<MAX_NAV_LIST_ITEM;i++)
    {
        if(is_used[i] == 0)
        {
            is_used[i] = 1;
            p = &SBNAVPOOL[i];
            p->next = p;
            p->prve = p;
            return p;

        }

    }

    return NULL;
}

void CreateNavListItemStatic(struct NavListItem* p)
{
    p->next = p;
    p->prve = p;
}

/**
 * @brief 在两个sb之间插个250
 * 
 * @param pre 
 * @param new 
 * @param next 
 */
void InserveNodeBetween(struct NavListItem* pre,struct NavListItem* new,struct NavListItem* next)
{
    new->next = next;
    new->prve = pre;

    pre->next = new;
    next->prve = new;

}

/**
 * @brief 尾插法
 * 
 * @param phead 
 */
void AddNavListItemTail(struct NavListItem* phead,struct NavListItem* new)
{
    /* 尾插：插到当前尾节点(phead->prve)与头节点(phead)之间 */
    InserveNodeBetween(phead->prve,new,phead);
}

/**
 * @brief 头插法
 * 
 * @param phead 
 * @param new 
 */
void AddNavListItemHead(struct NavListItem* phead,struct NavListItem* new)
{
    /* 头插：插到头节点(phead)与首个节点(phead->next)之间 */
    InserveNodeBetween(phead, new, phead->next);
}

