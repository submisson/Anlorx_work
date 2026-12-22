#include "ikd-Tree/ikd_Tree.h"
#include <cassert>
#include <iostream>
#include <random>
int main() {
    using Tree = KD_TREE<pcl::PointXYZ>;
    std::unique_ptr<Tree> tree(new Tree());
    Tree::PointVector points;
    for (int i=0;i<4000;++i) {
        pcl::PointXYZ p; p.x=float(i%40)*0.2f; p.y=float((i/40)%20)*0.2f; p.z=float(i/800)*0.2f;
        points.push_back(p);
    }
    tree->Build(points);
    assert(tree->validnum()==4000);
    Tree::PointVector nearest;
    std::vector<float> d;
    tree->Nearest_Search(points[100],5,nearest,d,10);
    assert(nearest.size()==5 && d[0]<1e-8f);
    // Repeated insertion/deletion forces synchronous rebuilds, including empty subtrees.
    for(int i=0;i<20;++i) {
        BoxPointType box{{-1,-1,-1},{float(i%5+1),10,10}};
        std::vector<BoxPointType> boxes{box};
        tree->Delete_Point_Boxes(boxes);
        tree->Add_Points(points,true);
        tree->Nearest_Search(points[100],5,nearest,d,10);
        assert(nearest.size()==5);
    }
    BoxPointType all{{-100,-100,-100},{100,100,100}};
    std::vector<BoxPointType> boxes{all};
    tree->Delete_Point_Boxes(boxes);
    assert(tree->validnum()==0);
    tree->Add_Points(points,false);
    assert(tree->validnum()==4000);
    tree->Build(points);
    assert(tree->validnum()==4000);
    std::cout << "ikd-Tree regression passed\n";
}
