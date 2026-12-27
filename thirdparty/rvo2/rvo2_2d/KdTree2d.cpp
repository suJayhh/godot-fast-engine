/*
 * KdTree2d.cpp
 * RVO2 Library
 *
 * Copyright 2008 University of North Carolina at Chapel Hill
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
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
 * <http://gamma.cs.unc.edu/RVO2/>
 */

#include "KdTree2d.h"

#include "Agent2d.h"
#include "RVOSimulator2d.h"
#include "Obstacle2d.h"

#if defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#define RVO2D_SSE
#include <emmintrin.h>
#endif

#if defined(_MSC_VER) && !defined(__clang__)
#include <intrin.h>
#endif

#include <limits>

namespace RVO2D {
	KdTree2D::KdTree2D(RVOSimulator2D *sim) : obstacleTree_(NULL), sim_(sim) { }

	KdTree2D::~KdTree2D()
	{
		deleteObstacleTree(obstacleTree_);
	}

	void KdTree2D::buildAgentTree(std::vector<Agent2D *> agents)
	{
		agents_.swap(agents);

		if (!agents_.empty()) {
			agentTree_.resize(2 * agents_.size() - 1);

			/* Keep the positions next to each other while building the tree. */
			agentBuildEntries_.resize(agents_.size());

			for (size_t i = 0; i < agents_.size(); ++i) {
				agentBuildEntries_[i].x = agents_[i]->position_.x();
				agentBuildEntries_[i].y = agents_[i]->position_.y();
				agentBuildEntries_[i].agent = agents_[i];
			}

			buildAgentTreeRecursive(0, agents_.size(), 0);

			for (size_t i = 0; i < agents_.size(); ++i) {
				agents_[i] = agentBuildEntries_[i].agent;
			}
		}

		/* Copy what's needed to query the tree. */
		agentQueryTree_.resize(agentTree_.size());

		if (!agents_.empty()) {
			buildAgentQueryTreeRecursive(0);
		}

		updateAgentCopies();
	}

	void KdTree2D::buildAgentQueryTreeRecursive(size_t node)
	{
		const AgentTreeNode &treeNode = agentTree_[node];
		AgentQueryNode &queryNode = agentQueryTree_[node];
		queryNode.begin = static_cast<uint32_t>(treeNode.begin);
		queryNode.end = static_cast<uint32_t>(treeNode.end);
		queryNode.isLeaf = treeNode.end - treeNode.begin <= MAX_LEAF_SIZE;

		if (!queryNode.isLeaf) {
			/* The left node is always the next one. */
			queryNode.right = static_cast<uint32_t>(treeNode.right);

			const AgentTreeNode *const children[2] = { &agentTree_[treeNode.left], &agentTree_[treeNode.right] };

			for (int i = 0; i < 2; ++i) {
				queryNode.childrenMin[i * 2] = children[i]->minX;
				queryNode.childrenMin[i * 2 + 1] = children[i]->minY;
				queryNode.childrenMax[i * 2] = children[i]->maxX;
				queryNode.childrenMax[i * 2 + 1] = children[i]->maxY;
			}

			buildAgentQueryTreeRecursive(treeNode.left);
			buildAgentQueryTreeRecursive(treeNode.right);
		}
	}

	void KdTree2D::updateAgentCopies()
	{
		const size_t PADDING = 4;
		agentPositionsX_.resize(agents_.size() + PADDING);
		agentPositionsY_.resize(agents_.size() + PADDING);
		agentFilters_.resize(agents_.size());

		for (size_t i = 0; i < agents_.size(); ++i) {
			Agent2D *const agent = agents_[i];
			agent->treeIndex_ = i;
			agentPositionsX_[i] = agent->position_.x();
			agentPositionsY_[i] = agent->position_.y();
			agentFilters_[i].avoidanceLayers = agent->avoidance_layers_;
			agentFilters_[i].avoidancePriority = agent->avoidance_priority_;
			agentFilters_[i].bottom = agent->elevation_;
			agentFilters_[i].top = agent->elevation_ + agent->height_;
		}
	}

	void KdTree2D::buildAgentTreeRecursive(size_t begin, size_t end, size_t node)
	{
		AgentBuildEntry *const entries = agentBuildEntries_.data();
		agentTree_[node].begin = begin;
		agentTree_[node].end = end;

		float minX = entries[begin].x;
		float maxX = minX;
		float minY = entries[begin].y;
		float maxY = minY;

		for (size_t i = begin + 1; i < end; ++i) {
			maxX = std::max(maxX, entries[i].x);
			minX = std::min(minX, entries[i].x);
			maxY = std::max(maxY, entries[i].y);
			minY = std::min(minY, entries[i].y);
		}

		agentTree_[node].minX = minX;
		agentTree_[node].maxX = maxX;
		agentTree_[node].minY = minY;
		agentTree_[node].maxY = maxY;

		if (end - begin > MAX_LEAF_SIZE) {
			/* No leaf node. */
			const bool isVertical = (maxX - minX > maxY - minY);
			const float splitValue = (isVertical ? 0.5f * (maxX + minX) : 0.5f * (maxY + minY));

			size_t left = begin;
			size_t right = end;

			while (left < right) {
				while (left < right && (isVertical ? entries[left].x : entries[left].y) < splitValue) {
					++left;
				}

				while (right > left && (isVertical ? entries[right - 1].x : entries[right - 1].y) >= splitValue) {
					--right;
				}

				if (left < right) {
					std::swap(entries[left], entries[right - 1]);
					++left;
					--right;
				}
			}

			if (left == begin) {
				++left;
				++right;
			}

			agentTree_[node].left = node + 1;
			agentTree_[node].right = node + 2 * (left - begin);

			buildAgentTreeRecursive(begin, left, agentTree_[node].left);
			buildAgentTreeRecursive(left, end, agentTree_[node].right);
		}
	}

	void KdTree2D::buildObstacleTree(std::vector<Obstacle2D *> obstacles)
	{
		deleteObstacleTree(obstacleTree_);

		obstacleTree_ = buildObstacleTreeRecursive(obstacles);
	}


	KdTree2D::ObstacleTreeNode *KdTree2D::buildObstacleTreeRecursive(const std::vector<Obstacle2D *> &obstacles)
	{
		if (obstacles.empty()) {
			return NULL;
		}
		else {
			ObstacleTreeNode *const node = new ObstacleTreeNode;

			size_t optimalSplit = 0;
			size_t minLeft = obstacles.size();
			size_t minRight = obstacles.size();

			for (size_t i = 0; i < obstacles.size(); ++i) {
				size_t leftSize = 0;
				size_t rightSize = 0;

				const Obstacle2D *const obstacleI1 = obstacles[i];
				const Obstacle2D *const obstacleI2 = obstacleI1->nextObstacle_;

				/* Compute optimal split node. */
				for (size_t j = 0; j < obstacles.size(); ++j) {
					if (i == j) {
						continue;
					}

					const Obstacle2D *const obstacleJ1 = obstacles[j];
					const Obstacle2D *const obstacleJ2 = obstacleJ1->nextObstacle_;

					const float j1LeftOfI = leftOf(obstacleI1->point_, obstacleI2->point_, obstacleJ1->point_);
					const float j2LeftOfI = leftOf(obstacleI1->point_, obstacleI2->point_, obstacleJ2->point_);

					if (j1LeftOfI >= -RVO_EPSILON && j2LeftOfI >= -RVO_EPSILON) {
						++leftSize;
					}
					else if (j1LeftOfI <= RVO_EPSILON && j2LeftOfI <= RVO_EPSILON) {
						++rightSize;
					}
					else {
						++leftSize;
						++rightSize;
					}

					if (std::make_pair(std::max(leftSize, rightSize), std::min(leftSize, rightSize)) >= std::make_pair(std::max(minLeft, minRight), std::min(minLeft, minRight))) {
						break;
					}
				}

				if (std::make_pair(std::max(leftSize, rightSize), std::min(leftSize, rightSize)) < std::make_pair(std::max(minLeft, minRight), std::min(minLeft, minRight))) {
					minLeft = leftSize;
					minRight = rightSize;
					optimalSplit = i;
				}
			}

			/* Build split node. */
			std::vector<Obstacle2D *> leftObstacles(minLeft);
			std::vector<Obstacle2D *> rightObstacles(minRight);

			size_t leftCounter = 0;
			size_t rightCounter = 0;
			const size_t i = optimalSplit;

			const Obstacle2D *const obstacleI1 = obstacles[i];
			const Obstacle2D *const obstacleI2 = obstacleI1->nextObstacle_;

			for (size_t j = 0; j < obstacles.size(); ++j) {
				if (i == j) {
					continue;
				}

				Obstacle2D *const obstacleJ1 = obstacles[j];
				Obstacle2D *const obstacleJ2 = obstacleJ1->nextObstacle_;

				const float j1LeftOfI = leftOf(obstacleI1->point_, obstacleI2->point_, obstacleJ1->point_);
				const float j2LeftOfI = leftOf(obstacleI1->point_, obstacleI2->point_, obstacleJ2->point_);

				if (j1LeftOfI >= -RVO_EPSILON && j2LeftOfI >= -RVO_EPSILON) {
					leftObstacles[leftCounter++] = obstacles[j];
				}
				else if (j1LeftOfI <= RVO_EPSILON && j2LeftOfI <= RVO_EPSILON) {
					rightObstacles[rightCounter++] = obstacles[j];
				}
				else {
					/* Split obstacle j. */
					const float t = det(obstacleI2->point_ - obstacleI1->point_, obstacleJ1->point_ - obstacleI1->point_) / det(obstacleI2->point_ - obstacleI1->point_, obstacleJ1->point_ - obstacleJ2->point_);

					const Vector2 splitpoint = obstacleJ1->point_ + t * (obstacleJ2->point_ - obstacleJ1->point_);

					Obstacle2D *const newObstacle = new Obstacle2D();
					newObstacle->point_ = splitpoint;
					newObstacle->prevObstacle_ = obstacleJ1;
					newObstacle->nextObstacle_ = obstacleJ2;
					newObstacle->isConvex_ = true;
					newObstacle->unitDir_ = obstacleJ1->unitDir_;

					newObstacle->id_ = sim_->obstacles_.size();

					sim_->obstacles_.push_back(newObstacle);

					obstacleJ1->nextObstacle_ = newObstacle;
					obstacleJ2->prevObstacle_ = newObstacle;

					if (j1LeftOfI > 0.0f) {
						leftObstacles[leftCounter++] = obstacleJ1;
						rightObstacles[rightCounter++] = newObstacle;
					}
					else {
						rightObstacles[rightCounter++] = obstacleJ1;
						leftObstacles[leftCounter++] = newObstacle;
					}
				}
			}

			node->obstacle = obstacleI1;
			node->left = buildObstacleTreeRecursive(leftObstacles);
			node->right = buildObstacleTreeRecursive(rightObstacles);
			return node;
		}
	}

	/* The value must not be zero. */
	static inline int countTrailingZeros(unsigned int value)
	{
#if defined(__GNUC__) || defined(__clang__)
		return __builtin_ctz(value);
#elif defined(_MSC_VER)
		unsigned long index;
		_BitScanForward(&index, value);
		return static_cast<int>(index);
#else
		int index = 0;

		while (!(value & 1)) {
			value >>= 1;
			++index;
		}

		return index;
#endif
	}

	/* Keeps the closest neighbors found so far, sorted by distance. */
	struct KdTree2D::AgentQuery {
		static const size_t MAX_NEIGHBORS = 16;

		const AgentQueryNode *nodes;
		const float *positionsX;
		const float *positionsY;
		const AgentFilter *filters;

		uint32_t agentIndex;
		uint32_t avoidanceMask;
		float avoidancePriority;
		float bottom;
		float top;
		float x;
		float y;

		float rangeSq;
		uint32_t maxNeighbors;
		uint32_t neighborCount;
#ifdef RVO2D_SSE
		__m128 distances[MAX_NEIGHBORS / 4];
		__m128i indices[MAX_NEIGHBORS / 4];
#else
		float distances[MAX_NEIGHBORS];
		uint32_t indices[MAX_NEIGHBORS];
#endif

		void reset(float newRangeSq)
		{
			rangeSq = newRangeSq;
			neighborCount = 0;

#ifdef RVO2D_SSE
			for (size_t i = 0; i < MAX_NEIGHBORS / 4; ++i) {
				distances[i] = _mm_set1_ps(std::numeric_limits<float>::infinity());
				indices[i] = _mm_setzero_si128();
			}
#endif
		}

		inline bool canAvoid(const AgentFilter &other) const
		{
			/* Check everything at once, as branches would often be mispredicted. */
			return !((int)((avoidanceMask & other.avoidanceLayers) == 0) | (int)(bottom > other.top) | (int)(top < other.bottom) | (int)(avoidancePriority > other.avoidancePriority));
		}

		inline void insert(uint32_t index, float distSq)
		{
			if (index == agentIndex || !canAvoid(filters[index])) {
				return;
			}

#ifdef RVO2D_SSE
			/* The ones that aren't used are infinitely far away. */
			const uint32_t groupCount = (maxNeighbors + 3) / 4;
			const __m128 newDistance = _mm_set1_ps(distSq);
			const __m128i newIndex = _mm_set1_epi32(static_cast<int>(index));

			/* Insert it after all of the ones that aren't further away, and move the rest. */
			__m128 previousDistances = _mm_setzero_ps();
			__m128i previousIndices = _mm_setzero_si128();
			__m128 previousCloser = _mm_castsi128_ps(_mm_set1_epi32(-1));

			for (uint32_t i = 0; i < groupCount; ++i) {
				const __m128 groupDistances = distances[i];
				const __m128i groupIndices = indices[i];
				const __m128 closer = _mm_cmple_ps(groupDistances, newDistance);

				/* Everything but the first one is moved within the group. */
				const __m128 movedDistances = _mm_move_ss(_mm_shuffle_ps(groupDistances, groupDistances, _MM_SHUFFLE(2, 1, 0, 0)), _mm_shuffle_ps(previousDistances, previousDistances, _MM_SHUFFLE(3, 3, 3, 3)));
				const __m128i movedIndices = _mm_or_si128(_mm_slli_si128(groupIndices, 4), _mm_srli_si128(previousIndices, 12));
				/* If the previous one is closer but this one isn't, it's the place for the new one. */
				const __m128 movedCloser = _mm_move_ss(_mm_shuffle_ps(closer, closer, _MM_SHUFFLE(2, 1, 0, 0)), _mm_shuffle_ps(previousCloser, previousCloser, _MM_SHUFFLE(3, 3, 3, 3)));
				const __m128i closerInteger = _mm_castps_si128(closer);
				const __m128i movedCloserInteger = _mm_castps_si128(movedCloser);

				const __m128 otherDistances = _mm_or_ps(_mm_and_ps(movedCloser, newDistance), _mm_andnot_ps(movedCloser, movedDistances));
				const __m128i otherIndices = _mm_or_si128(_mm_and_si128(movedCloserInteger, newIndex), _mm_andnot_si128(movedCloserInteger, movedIndices));
				distances[i] = _mm_or_ps(_mm_and_ps(closer, groupDistances), _mm_andnot_ps(closer, otherDistances));
				indices[i] = _mm_or_si128(_mm_and_si128(closerInteger, groupIndices), _mm_andnot_si128(closerInteger, otherIndices));

				previousDistances = groupDistances;
				previousIndices = groupIndices;
				previousCloser = closer;
			}

			if (neighborCount < maxNeighbors) {
				++neighborCount;
			}

			if (neighborCount == maxNeighbors) {
				rangeSq = getDistance(neighborCount - 1);
			}
#else
			if (neighborCount < maxNeighbors) {
				++neighborCount;
			}

			uint32_t i = neighborCount - 1;

			while (i != 0 && distSq < distances[i - 1]) {
				distances[i] = distances[i - 1];
				indices[i] = indices[i - 1];
				--i;
			}

			distances[i] = distSq;
			indices[i] = index;

			if (neighborCount == maxNeighbors) {
				rangeSq = distances[neighborCount - 1];
			}
#endif
		}

		inline float getDistance(uint32_t neighbor) const
		{
			return reinterpret_cast<const float *>(distances)[neighbor];
		}

		inline uint32_t getIndex(uint32_t neighbor) const
		{
#ifdef RVO2D_SSE
			uint32_t group[4];
			_mm_storeu_si128(reinterpret_cast<__m128i *>(group), indices[neighbor / 4]);
			return group[neighbor % 4];
#else
			return indices[neighbor];
#endif
		}

		void queryLeaf(const AgentQueryNode &node)
		{
#ifdef RVO2D_SSE
			const __m128 agentX = _mm_set1_ps(x);
			const __m128 agentY = _mm_set1_ps(y);

			for (uint32_t i = node.begin; i < node.end; i += 4) {
				const __m128 dx = _mm_sub_ps(agentX, _mm_loadu_ps(positionsX + i));
				const __m128 dy = _mm_sub_ps(agentY, _mm_loadu_ps(positionsY + i));
				const __m128 distSq = _mm_add_ps(_mm_mul_ps(dx, dx), _mm_mul_ps(dy, dy));
				unsigned int inRange = static_cast<unsigned int>(_mm_movemask_ps(_mm_cmplt_ps(distSq, _mm_set1_ps(rangeSq))));

				/* Ignore the ones after the end. */
				if (node.end - i < 4) {
					inRange &= (1u << (node.end - i)) - 1;
				}

				if (inRange != 0) {
					float groupDistances[4];
					_mm_storeu_ps(groupDistances, distSq);

					do {
						const int j = countTrailingZeros(inRange);
						inRange &= inRange - 1;

						/* The range might have changed. */
						if (groupDistances[j] < rangeSq) {
							insert(i + j, groupDistances[j]);
						}
					} while (inRange != 0);
				}
			}
#else
			for (uint32_t i = node.begin; i < node.end; ++i) {
				const float distSq = sqr(x - positionsX[i]) + sqr(y - positionsY[i]);

				if (distSq < rangeSq) {
					insert(i, distSq);
				}
			}
#endif
		}

		void query(uint32_t nodeIndex)
		{
			const AgentQueryNode &node = nodes[nodeIndex];

			if (node.isLeaf) {
				queryLeaf(node);
				return;
			}

			float childrenDistSq[2];
#ifdef RVO2D_SSE
			const __m128 position = _mm_setr_ps(x, y, x, y);
			__m128 distance = _mm_max_ps(_mm_sub_ps(_mm_loadu_ps(node.childrenMin), position), _mm_sub_ps(position, _mm_loadu_ps(node.childrenMax)));
			distance = _mm_max_ps(distance, _mm_setzero_ps());
			distance = _mm_mul_ps(distance, distance);
			distance = _mm_add_ps(_mm_shuffle_ps(distance, distance, _MM_SHUFFLE(2, 0, 2, 0)), _mm_shuffle_ps(distance, distance, _MM_SHUFFLE(3, 1, 3, 1)));
			_mm_store_ss(&childrenDistSq[0], distance);
			_mm_store_ss(&childrenDistSq[1], _mm_shuffle_ps(distance, distance, _MM_SHUFFLE(1, 1, 1, 1)));
#else
			for (int i = 0; i < 2; ++i) {
				const float dx = std::max(0.0f, std::max(node.childrenMin[i * 2] - x, x - node.childrenMax[i * 2]));
				const float dy = std::max(0.0f, std::max(node.childrenMin[i * 2 + 1] - y, y - node.childrenMax[i * 2 + 1]));
				childrenDistSq[i] = sqr(dx) + sqr(dy);
			}
#endif

			/* Start with the closest one. */
			const uint32_t children[2] = { nodeIndex + 1, node.right };
			const int first = childrenDistSq[0] < childrenDistSq[1] ? 0 : 1;

			if (childrenDistSq[first] < rangeSq) {
				query(children[first]);

				if (childrenDistSq[1 - first] < rangeSq) {
					query(children[1 - first]);
				}
			}
		}
	};

	void KdTree2D::computeAgentNeighbors(Agent2D *agent, float &rangeSq) const
	{
		if (agents_.empty()) {
			return;
		}

		if (agent->maxNeighbors_ > AgentQuery::MAX_NEIGHBORS) {
			queryAgentTreeRecursive(agent, rangeSq, 0);
			return;
		}

		AgentQuery query;
		query.nodes = agentQueryTree_.data();
		query.positionsX = agentPositionsX_.data();
		query.positionsY = agentPositionsY_.data();
		query.filters = agentFilters_.data();
		query.agentIndex = agent->treeIndex_ < agents_.size() && agents_[agent->treeIndex_] == agent ? static_cast<uint32_t>(agent->treeIndex_) : std::numeric_limits<uint32_t>::max();
		query.avoidanceMask = agent->avoidance_mask_;
		query.avoidancePriority = agent->avoidance_priority_;
		query.bottom = agent->elevation_;
		query.top = agent->elevation_ + agent->height_;
		query.x = agent->position_.x();
		query.y = agent->position_.y();
		query.maxNeighbors = static_cast<uint32_t>(agent->maxNeighbors_);

		/*
		 * Neighbors tend to be about as far as they were in the previous step.
		 * Ignoring the ones that are further away doesn't change the result as
		 * long as enough of them are found, otherwise query the whole range.
		 */
		const float RANGE_MARGIN = 1.2f;
		const float expectedRangeSq = agent->previousRangeSq_ * RANGE_MARGIN;
		bool found = false;

		if (expectedRangeSq < rangeSq) {
			query.reset(expectedRangeSq);
			query.query(0);
			found = query.neighborCount == query.maxNeighbors;
		}

		if (!found) {
			query.reset(rangeSq);
			query.query(0);
		}

		rangeSq = query.rangeSq;
		agent->previousRangeSq_ = query.neighborCount == query.maxNeighbors ? query.rangeSq : std::numeric_limits<float>::infinity();
		agent->agentNeighbors_.resize(query.neighborCount);

		for (uint32_t i = 0; i < query.neighborCount; ++i) {
			agent->agentNeighbors_[i] = std::make_pair(query.getDistance(i), static_cast<const Agent2D *>(agents_[query.getIndex(i)]));
		}
	}

	void KdTree2D::computeObstacleNeighbors(Agent2D *agent, float rangeSq) const
	{
		queryObstacleTreeRecursive(agent, rangeSq, obstacleTree_);
	}

	void KdTree2D::deleteObstacleTree(ObstacleTreeNode *node)
	{
		if (node != NULL) {
			deleteObstacleTree(node->left);
			deleteObstacleTree(node->right);
			delete node;
		}
	}

	static inline float distSqToNode(const KdTree2D::AgentTreeNode &node, const Vector2 &position)
	{
		return sqr(std::max(0.0f, node.minX - position.x())) + sqr(std::max(0.0f, position.x() - node.maxX)) + sqr(std::max(0.0f, node.minY - position.y())) + sqr(std::max(0.0f, position.y() - node.maxY));
	}

	void KdTree2D::queryAgentTreeRecursive(Agent2D *agent, float &rangeSq, size_t node) const
	{
		const AgentTreeNode &treeNode = agentTree_[node];
		const Vector2 position = agent->position_;

		if (treeNode.end - treeNode.begin <= MAX_LEAF_SIZE) {
			for (size_t i = treeNode.begin; i < treeNode.end; ++i) {
				if (absSq(position - Vector2(agentPositionsX_[i], agentPositionsY_[i])) < rangeSq) {
					agent->insertAgentNeighbor(agents_[i], rangeSq);
				}
			}
		}
		else {
			const float distSqLeft = distSqToNode(agentTree_[treeNode.left], position);
			const float distSqRight = distSqToNode(agentTree_[treeNode.right], position);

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

	void KdTree2D::queryObstacleTreeRecursive(Agent2D *agent, float rangeSq, const ObstacleTreeNode *node) const
	{
		if (node == NULL) {
			return;
		}
		else {
			const Obstacle2D *const obstacle1 = node->obstacle;
			const Obstacle2D *const obstacle2 = obstacle1->nextObstacle_;

			const float agentLeftOfLine = leftOf(obstacle1->point_, obstacle2->point_, agent->position_);

			queryObstacleTreeRecursive(agent, rangeSq, (agentLeftOfLine >= 0.0f ? node->left : node->right));

			const float distSqLine = sqr(agentLeftOfLine) / absSq(obstacle2->point_ - obstacle1->point_);

			if (distSqLine < rangeSq) {
				if (agentLeftOfLine < 0.0f) {
					/*
					 * Try obstacle at this node only if agent is on right side of
					 * obstacle (and can see obstacle).
					 */
					agent->insertObstacleNeighbor(node->obstacle, rangeSq);
				}

				/* Try other side of line. */
				queryObstacleTreeRecursive(agent, rangeSq, (agentLeftOfLine >= 0.0f ? node->right : node->left));

			}
		}
	}

	bool KdTree2D::queryVisibility(const Vector2 &q1, const Vector2 &q2, float radius) const
	{
		return queryVisibilityRecursive(q1, q2, radius, obstacleTree_);
	}

	bool KdTree2D::queryVisibilityRecursive(const Vector2 &q1, const Vector2 &q2, float radius, const ObstacleTreeNode *node) const
	{
		if (node == NULL) {
			return true;
		}
		else {
			const Obstacle2D *const obstacle1 = node->obstacle;
			const Obstacle2D *const obstacle2 = obstacle1->nextObstacle_;

			const float q1LeftOfI = leftOf(obstacle1->point_, obstacle2->point_, q1);
			const float q2LeftOfI = leftOf(obstacle1->point_, obstacle2->point_, q2);
			const float invLengthI = 1.0f / absSq(obstacle2->point_ - obstacle1->point_);

			if (q1LeftOfI >= 0.0f && q2LeftOfI >= 0.0f) {
				return queryVisibilityRecursive(q1, q2, radius, node->left) && ((sqr(q1LeftOfI) * invLengthI >= sqr(radius) && sqr(q2LeftOfI) * invLengthI >= sqr(radius)) || queryVisibilityRecursive(q1, q2, radius, node->right));
			}
			else if (q1LeftOfI <= 0.0f && q2LeftOfI <= 0.0f) {
				return queryVisibilityRecursive(q1, q2, radius, node->right) && ((sqr(q1LeftOfI) * invLengthI >= sqr(radius) && sqr(q2LeftOfI) * invLengthI >= sqr(radius)) || queryVisibilityRecursive(q1, q2, radius, node->left));
			}
			else if (q1LeftOfI >= 0.0f && q2LeftOfI <= 0.0f) {
				/* One can see through obstacle from left to right. */
				return queryVisibilityRecursive(q1, q2, radius, node->left) && queryVisibilityRecursive(q1, q2, radius, node->right);
			}
			else {
				const float point1LeftOfQ = leftOf(q1, q2, obstacle1->point_);
				const float point2LeftOfQ = leftOf(q1, q2, obstacle2->point_);
				const float invLengthQ = 1.0f / absSq(q2 - q1);

				return (point1LeftOfQ * point2LeftOfQ >= 0.0f && sqr(point1LeftOfQ) * invLengthQ > sqr(radius) && sqr(point2LeftOfQ) * invLengthQ > sqr(radius) && queryVisibilityRecursive(q1, q2, radius, node->left) && queryVisibilityRecursive(q1, q2, radius, node->right));
			}
		}
	}
}
