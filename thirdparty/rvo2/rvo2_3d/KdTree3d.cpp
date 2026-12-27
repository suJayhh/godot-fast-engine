/*
 * KdTree.cpp
 * RVO2-3D Library
 *
 * Copyright 2008 University of North Carolina at Chapel Hill
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Please send all bug reports to <geom@cs.unc.edu>.
 *
 * The authors may be contacted via:
 *
 * Jur van den Berg, Stephen J. Guy, Jamie Snape, Ming C. Lin, Dinesh Manocha
 * Dept. of Computer Science
 * 201 S. Columbia St.
 * Frederick P. Brooks, Jr. Computer Science Bldg.
 * Chapel Hill, N.C. 27599-3175
 * United States of America
 *
 * <https://gamma.cs.unc.edu/RVO2/>
 */

#include "KdTree3d.h"

#include <algorithm>

#include "Agent3d.h"
#include "Definitions.h"
#include "RVOSimulator3d.h"

#if defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#define RVO3D_SSE
#include <emmintrin.h>
#endif

namespace RVO3D {
	const size_t RVO3D_MAX_LEAF_SIZE = 10;

	KdTree3D::KdTree3D(RVOSimulator3D *sim) : sim_(sim) { }

	void KdTree3D::buildAgentTree(std::vector<Agent3D *> agents)
	{
		agents_.swap(agents);

		if (!agents_.empty()) {
			agentTree_.resize(2 * agents_.size() - 1);

			/* Keep the positions next to each other while building the tree. */
			agentBuildEntries_.resize(agents_.size());

			for (size_t i = 0; i < agents_.size(); ++i) {
				agentBuildEntries_[i].position = agents_[i]->position_;
				agentBuildEntries_[i].agent = agents_[i];
			}

			buildAgentTreeRecursive(0, agents_.size(), 0);

			for (size_t i = 0; i < agents_.size(); ++i) {
				agents_[i] = agentBuildEntries_[i].agent;
			}
		}

		updateAgentCopies();
	}

	void KdTree3D::updateAgentCopies()
	{
		/* So reading four values at once is always possible. */
		const size_t PADDING = 3;

		for (size_t i = 0; i < 3; ++i) {
			agentPositions_[i].resize(agents_.size() + PADDING);
		}

		for (size_t i = 0; i < agents_.size(); ++i) {
			agents_[i]->treeIndex_ = i;

			for (size_t j = 0; j < 3; ++j) {
				agentPositions_[j][i] = agents_[i]->position_[j];
			}
		}
	}

	void KdTree3D::buildAgentTreeRecursive(size_t begin, size_t end, size_t node)
	{
		agentTree_[node].begin = begin;
		agentTree_[node].end = end;

		AgentBuildEntry3D *const entries = agentBuildEntries_.data();
		Vector3 minCoord = entries[begin].position;
		Vector3 maxCoord = minCoord;

		for (size_t i = begin + 1; i < end; ++i) {
			for (size_t j = 0; j < 3; ++j) {
				maxCoord[j] = std::max(maxCoord[j], entries[i].position[j]);
				minCoord[j] = std::min(minCoord[j], entries[i].position[j]);
			}
		}

		agentTree_[node].minCoord = minCoord;
		agentTree_[node].maxCoord = maxCoord;

		if (end - begin > RVO3D_MAX_LEAF_SIZE) {
			/* No leaf node. */
			size_t coord;

			if (maxCoord[0] - minCoord[0] > maxCoord[1] - minCoord[1] && maxCoord[0] - minCoord[0] > maxCoord[2] - minCoord[2]) {
				coord = 0;
			}
			else if (maxCoord[1] - minCoord[1] > maxCoord[2] - minCoord[2]) {
				coord = 1;
			}
			else {
				coord = 2;
			}

			const float splitValue = 0.5f * (maxCoord[coord] + minCoord[coord]);

			size_t left = begin;

			size_t right = end;

			while (left < right) {
				while (left < right && entries[left].position[coord] < splitValue) {
					++left;
				}

				while (right > left && entries[right - 1].position[coord] >= splitValue) {
					--right;
				}

				if (left < right) {
					std::swap(entries[left], entries[right - 1]);
					++left;
					--right;
				}
			}

			size_t leftSize = left - begin;

			if (leftSize == 0) {
				++leftSize;
				++left;
				++right;
			}

			agentTree_[node].left = node + 1;
			agentTree_[node].right = node + 2 * leftSize;

			buildAgentTreeRecursive(begin, left, agentTree_[node].left);
			buildAgentTreeRecursive(left, end, agentTree_[node].right);
		}
	}

	void KdTree3D::computeAgentNeighbors(Agent3D *agent, float rangeSq) const
	{
		queryAgentTreeRecursive(agent, rangeSq, 0);
	}

	static inline float distSqToNode(const KdTree3D::AgentTreeNode3D &node, const Vector3 &position)
	{
		float distSq = 0.0f;

		for (size_t i = 0; i < 3; ++i) {
			distSq += sqr(std::max(0.0f, std::max(node.minCoord[i] - position[i], position[i] - node.maxCoord[i])));
		}

		return distSq;
	}

	void KdTree3D::queryAgentTreeRecursive(Agent3D *agent, float &rangeSq, size_t node) const
	{
		const AgentTreeNode3D &treeNode = agentTree_[node];

		if (treeNode.end - treeNode.begin <= RVO3D_MAX_LEAF_SIZE) {
			const float *const positionsX = agentPositions_[0].data();
			const float *const positionsY = agentPositions_[1].data();
			const float *const positionsZ = agentPositions_[2].data();
			size_t i = treeNode.begin;

#ifdef RVO3D_SSE
			const __m128 agentX = _mm_set1_ps(agent->position_.x());
			const __m128 agentY = _mm_set1_ps(agent->position_.y());
			const __m128 agentZ = _mm_set1_ps(agent->position_.z());

			for (; i < treeNode.end; i += 4) {
				const __m128 dx = _mm_sub_ps(agentX, _mm_loadu_ps(positionsX + i));
				const __m128 dy = _mm_sub_ps(agentY, _mm_loadu_ps(positionsY + i));
				const __m128 dz = _mm_sub_ps(agentZ, _mm_loadu_ps(positionsZ + i));
				const __m128 distSq = _mm_add_ps(_mm_add_ps(_mm_mul_ps(dx, dx), _mm_mul_ps(dy, dy)), _mm_mul_ps(dz, dz));
				const int inRange = _mm_movemask_ps(_mm_cmplt_ps(distSq, _mm_set1_ps(rangeSq)));

				if (inRange != 0) {
					/* The range might change after each one, but it's checked again. */
					for (size_t j = 0; j < 4 && i + j < treeNode.end; ++j) {
						if (inRange & (1 << j)) {
							agent->insertAgentNeighbor(agents_[i + j], rangeSq);
						}
					}
				}
			}
#else
			for (; i < treeNode.end; ++i) {
				if (absSq(agent->position_ - Vector3(positionsX[i], positionsY[i], positionsZ[i])) < rangeSq) {
					agent->insertAgentNeighbor(agents_[i], rangeSq);
				}
			}
#endif
		}
		else {
			const float distSqLeft = distSqToNode(agentTree_[treeNode.left], agent->position_);
			const float distSqRight = distSqToNode(agentTree_[treeNode.right], agent->position_);

			if (distSqLeft < distSqRight) {
				if (distSqLeft < rangeSq) {
					queryAgentTreeRecursive(agent, rangeSq, treeNode.left);

					if (distSqRight < rangeSq) {
						queryAgentTreeRecursive(agent, rangeSq, treeNode.right);
					}
				}
			}
			else {
				if (distSqRight < rangeSq) {
					queryAgentTreeRecursive(agent, rangeSq, treeNode.right);

					if (distSqLeft < rangeSq) {
						queryAgentTreeRecursive(agent, rangeSq, treeNode.left);
					}
				}
			}
		}
	}
}
